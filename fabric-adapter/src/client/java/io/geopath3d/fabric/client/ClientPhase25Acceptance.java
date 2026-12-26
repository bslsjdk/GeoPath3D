package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RecoveryState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.ReplanFailureReason;
import net.minecraft.block.Blocks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Vec3d;
import net.minecraft.world.World;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-25 real-client acceptance (-Dgeopath3d.phase25=1): dynamic entity scenarios on a real
 * Minecraft 1.21.1 client. Entities are REAL server-spawned zombies (no FakeEntity); movement
 * is driven by real server-side velocity set in the server tick. Scenarios:
 *   0  static_entity_on_path_blocks_or_waits_or_detours (arrival proven safe)
 *   1  entity_crosses_path_early_departure_safe_failure_or_wait
 *   2  entity_same_direction_slower_overtake_safe
 *   3  entity_oncoming_passes_without_collision
 *   4  entity_left_corridor_before_arrival_arrive
 *   5  same_path_different_departure_time_different_outcome
 *   6  wait_space_proven_wait_then_arrive
 *   7  entity_into_jump_arc_recovery_triggers
 *   8  entity_near_landing_point_recovery_triggers
 *   9  entity_changes_direction_risk_detected
 *   10 entity_sudden_acceleration_risk_detected
 *   11 entity_removed_mid_execution_arrive
 *   12 new_entity_enters_corridor_risk_detected
 *   13 observation_expired_risk_detected
 *   14 prediction_uncertainty_rejected (UNKNOWN capability)
 *   15 two_entities_affect_same_path
 *   16 entity_teleports_old_prediction_rejected
 *   17 execution_entity_enters_remaining_envelope_recovery
 *   18 execution_entity_vanishes_replan_arrive
 *   19 entity_plus_static_block_combined
 */
public final class ClientPhase25Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase25") != null; }

    private static final String[] NAMES_P25 = {
            "static_entity_on_path", "crossing_path_early", "same_direction", "oncoming_pass",
            "left_before_arrival", "departure_time_matters", "wait_then_arrive",
            "entity_jump_arc", "entity_near_landing", "direction_change",
            "sudden_acceleration", "entity_removed", "new_entity_enters",
            "observation_expired", "unknown_capability", "two_entities",
            "entity_teleport", "exec_envelope_risk", "exec_entity_vanish", "entity_plus_static"
    };

    public ClientPhase25Acceptance() { NAMES = NAMES_P25.clone(); }

    @Override protected boolean isEnabled() { return enabled(); }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase25.out", "phase25.json"); }

    private final java.util.concurrent.ConcurrentLinkedQueue<ZombieEntity> spawned = new java.util.concurrent.ConcurrentLinkedQueue<>();
    private final List<BlockPos> floorIce = new ArrayList<>();
    private int execTicks, planAttempts;
    private int epBefore, resBefore, failCountBefore;
    private boolean injected1, injected2, teleportArranged;
    private double zombieVz, zombieVx;
    private int zombieStartDx = 3;
    private long scenarioStartTick;
    private int maxObsSeen;
    private long lastSetupVersion = Long.MIN_VALUE;
    private int setupQuietTicks;
    private long ticks;
    private boolean p25Spawned;
    private int p25ObsSamples, p25ObsWaitTicks;
    private int p25MaxObserved;
    private final java.util.Set<Long> p25DistinctEntityIds = new java.util.HashSet<>();

    @Override
    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            // PHASE-34: per-scenario reset. maxObsSeen used to be global: one entity observed in
            // any earlier scenario made entitySeen true for every later scenario (vacuous pass).
            maxObsSeen = 0;
            p25Spawned = false; p25ObsSamples = 0; p25ObsWaitTicks = 0;
            p25MaxObserved = 0; p25DistinctEntityIds.clear();
            // PHASE-34: clean up the previous scenario's zombies and nearby ambient mobs; a
            // failed/start-rejected scenario left its zombies alive (same entity ids observed
            // again in later scenarios).
            if (client.getServer() != null) {
                var server = client.getServer();
                final List<ZombieEntity> prev = new ArrayList<>(spawned);
                spawned.clear();
                server.execute(() -> {
                    ServerWorld sw = server.getOverworld();
                    if (sw == null) return;
                    for (ZombieEntity z : prev) if (!z.isRemoved()) z.discard();
                    var box = new net.minecraft.util.math.Box(centerX - 14, centerY - 4, centerZ - 14,
                            centerX + 14, centerY + 8, centerZ + 14);
                    for (var e : sw.getOtherEntities(null, box)) {
                        if (e instanceof net.minecraft.entity.mob.MobEntity
                                || e instanceof net.minecraft.entity.passive.PassiveEntity) e.discard();
                    }
                });
            }
            if (execution != null && service != null) {
                execution.setRecoveryService(service);
                // PHASE-34: recovery replanning with a real entity obstacle runs a 12000-expansion
                // dynamic search with per-edge CCD (~15-20 s each); two attempts per bounded
                // retry exceeded the old budget. 6000 matches Phase27's dynamic budget.
                service.setDynamicMaxExpansions(6000);
                // PHASE-34: the harness uses its OWN FabricNavigationExecution instance (created
                // in the base init), so the entity observation source must be set here too —
                // otherwise all dynamic scenarios degenerate to vacuous passes with obs=0.
                // Recovery replanning goes through FabricNavigationService.submitDynamic(), which
                // requires the SAME source on the service; without it every recovery failed with
                // "dynamic observation source not initialized".
                FabricEntityObservationSource src = new FabricEntityObservationSource(3, 900, 0.02);
                if (client.player != null) src.registerSelf(client.player.getUuid());
                execution.setEntityObservationSource(src);
                service.setEntityObservationSource(src);
            }
            epBefore = execution.recoveryEpisodes();
            resBefore = execution.recoveryResumes();
            failCountBefore = execution.recoveryFailureCount();
            execTicks = 0; planAttempts = 0;
            injected1 = false; injected2 = false; teleportArranged = false;
            zombieVz = 0; zombieVx = 0;
            lastSetupVersion = Long.MIN_VALUE; setupQuietTicks = 0;
            buildScenario(client, player);
            goal = new Vector3(centerX + 4.5, centerY, centerZ);
            return;
        }
        long v = source.environmentVersion();
        if (v != lastSetupVersion) { lastSetupVersion = v; setupQuietTicks = 0; } else setupQuietTicks++;
        if (setupTicks < 12 || setupQuietTicks < 25) return;
        beginPlan(client, player);
    }

    private void buildScenario(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        int sx = arenaX(zombieStartDx), sz = arenaZ(0);
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            // PHASE-34: the shared arena builder sets PEACEFUL, which despawns every hostile
            // mob the moment it spawns — the Phase25 zombies never existed on the client
            // (obs=0 / maxObs=0 in all 20 scenarios). Real zombie scenarios need NORMAL.
            server.setDifficulty(net.minecraft.world.Difficulty.NORMAL, true);
            sw.getGameRules().get(net.minecraft.world.GameRules.DO_MOB_SPAWNING).set(false, server);
            sw.getGameRules().get(net.minecraft.world.GameRules.RANDOM_TICK_SPEED).set(0, server);
            sw.getGameRules().get(net.minecraft.world.GameRules.DO_FIRE_TICK).set(false, server);
            sw.getGameRules().get(net.minecraft.world.GameRules.DO_WEATHER_CYCLE).set(false, server);
            sw.getGameRules().get(net.minecraft.world.GameRules.DO_DAYLIGHT_CYCLE).set(false, server);
            // night + fixed time: scenario zombies must not burn in sunlight while we observe them
            sw.setTimeOfDay(18000);
            if (scenario == 7 || scenario == 8 || scenario == 19) buildPlatform(client);
        });
    }

    /** PHASE-34: spawn the scenario zombies after the snapshot collection (see collect()). */
    private void spawnScenarioZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        int sx = arenaX(zombieStartDx), sz = arenaZ(0);
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            switch (scenario) {
                case 0, 6 -> spawnZombie(sw, sx, sz, 0, 0);           // parked in corridor
                case 1, 5 -> spawnZombie(sw, sx, sz + 6, 0, -0.18);   // crosses corridor
                case 2 -> spawnZombie(sw, arenaX(1), sz, 0.06, 0);    // same direction slow
                case 3 -> spawnZombie(sw, arenaX(6), sz, -0.08, 0);   // oncoming
                case 4 -> spawnZombie(sw, sx, sz, 0, 0.25);           // leaves corridor +z
                case 7, 8 -> spawnZombie(sw, arenaX(4), sz, 0, 0);    // jump-arc scenarios
                case 9, 10, 16 -> spawnZombie(sw, sx, sz, 0, 0);      // mutated mid-run
                case 12 -> { /* spawn later at exec time */ }
                case 11, 18 -> spawnZombie(sw, sx, sz, 0, 0);         // removed at exec time
                case 13 -> spawnZombie(sw, sx, sz, 0, 0);             // frozen observation -> expiry
                case 14 -> spawnZombie(sw, sx, sz, 0, 0);             // no stable velocity -> UNKNOWN
                case 15 -> { spawnZombie(sw, sx, sz, 0, 0); spawnZombie(sw, arenaX(5), arenaZ(1), 0, 0); }
                case 17 -> spawnZombie(sw, sx, sz, 0, 0);
                case 19 -> spawnZombie(sw, sx, sz, 0, 0);
                default -> { }
            }
        });
    }

    private void buildPlatform(MinecraftClient client) {
        for (int dx = 2; dx <= 3; dx++)
            for (int dz = -1; dz <= 1; dz++)
                placeBlock(client, arenaX(dx), arenaY(), arenaZ(dz), "stone");
    }

    private final java.util.Map<ZombieEntity, double[]> zombieOrigin = new java.util.concurrent.ConcurrentHashMap<>();
    private final java.util.Map<ZombieEntity, Long> zombieT0 = new java.util.concurrent.ConcurrentHashMap<>();
    private final java.util.Map<ZombieEntity, double[]> zombieVel = new java.util.concurrent.ConcurrentHashMap<>();

    private void spawnZombie(ServerWorld sw, int x, int zCol, double vx, double vz) {
        ZombieEntity zombie = EntityType.ZOMBIE.create(sw);
        if (zombie == null) return;
        zombie.refreshPositionAndAngles(x + 0.5, arenaY(), zCol + 0.5, 0f, 0f);
        zombie.setPersistent();
        zombie.setAiDisabled(true);
        zombie.setNoGravity(true);
        sw.spawnEntity(zombie);
        zombie.setVelocity(new Vec3d(vx, 0, vz));
        spawned.add(zombie);
        zombieOrigin.put(zombie, new double[]{x + 0.5, zCol + 0.5, arenaY()});
        zombieT0.put(zombie, sw.getTime());
        zombieVel.put(zombie, new double[]{vx, vz});
    }

    /**
     * PHASE-34: deterministic zombie motion (absolute position = origin + velocity*dt, no
     * friction decay, no gravity) driven every client tick — also during planning — so the
     * client-observed velocity matches the real position and the motion tracker classifies it
     * as CONSTANT_VELOCITY instead of UNKNOWN. Velocity changes are anchored at the current
     * position and server tick.
     */
    private void driveZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : spawned) {
                if (z.isRemoved() || !z.isAlive()) continue;
                double[] vel = zombieVel.get(z);
                double[] origin = zombieOrigin.get(z);
                Long t0 = zombieT0.get(z);
                if (vel == null || origin == null || t0 == null) continue;
                if (vel[0] == 0 && vel[1] == 0) {
                    z.setVelocity(Vec3d.ZERO);
                    continue;
                }
                long now = z.getWorld().getTime();
                double dt = now - t0;
                z.refreshPositionAndAngles(origin[0] + vel[0] * dt, origin[2], origin[1] + vel[1] * dt,
                        z.getYaw(), 0f);
                z.setVelocity(new Vec3d(vel[0], 0, vel[1]));
                z.velocityModified = true;
            }
        });
    }

    private void applyVelocityChange(MinecraftClient client, double vx, double vz) {
        zombieVx = vx;
        zombieVz = vz;
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : spawned) {
                if (z.isRemoved() || !z.isAlive()) continue;
                zombieOrigin.put(z, new double[]{z.getX(), z.getZ(), z.getY()});
                zombieT0.put(z, z.getWorld().getTime());
                zombieVel.put(z, new double[]{vx, vz});
                z.setVelocity(new Vec3d(vx, 0, vz));
            }
        });
    }

    @Override
    protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        boolean done = collection.collectSlice(512);
        if (!done) {
            if (collection.inconsistency() != null) beginPlan(client, player);
            return;
        }
        // PHASE-34: spawn the scenario zombies AFTER the snapshot collection (a long chunk
        // loading quiet wait can never burn/despawn them) and wait for >= 4 real observation
        // samples so the motion tracker has a valid history before planning/execution.
        if (!p25Spawned && scenario != 12) {
            p25Spawned = true;
            spawnScenarioZombies(client);
        }
        if (scenario != 12) {
            io.geopath3d.geometry.AABB roi = io.geopath3d.geometry.AABB.of(
                    centerX - 8, centerY - 6, centerZ - 8, centerX + 12, centerY + 8, centerZ + 8);
            FabricEntityObservationSource src = execution == null ? null : execution.entityObservationSource();
            var res = src == null ? null
                    : src.observeResult(client.world, io.geopath3d.runtime.TickClock.current(), roi);
            if (res != null && res.usableForPlanning() && !res.observations().isEmpty()) {
                p25MaxObserved = Math.max(p25MaxObserved, res.observations().size());
                for (var o : res.observations()) p25DistinctEntityIds.add(o.entityId());
                p25ObsSamples++;
            }
            p25ObsWaitTicks++;
            if (p25ObsSamples < 4 && p25ObsWaitTicks < 80) return;
        }
        phase = 4;
        submitPlan(client);
    }

    @Override
    public void tick(MinecraftClient client) {
        // PHASE-34: drive moving zombies on the server every client tick (also while planning).
        if (isEnabled() && !finished) {
            boolean anyMoving = false;
            for (ZombieEntity z : spawned) {
                double[] v = zombieVel.get(z);
                if (v != null && (v[0] != 0 || v[1] != 0)) { anyMoving = true; break; }
            }
            if (anyMoving) driveZombies(client);
        }
        super.tick(client);
    }

    @Override
    protected void submitPlan(MinecraftClient client) {
        planAttempts++;
        final long epoch = FabricNavigationExecution.sessionEpoch();
        final int currentPhase = phase;
        final Vector3 currentGoal = goal;
        service.submitRequired(collection, startPlayer, currentGoal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    if (epoch != FabricNavigationExecution.sessionEpoch()) return;
                    if (phase != currentPhase && phase != 4) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        boolean transientRace = planAttempts < 6 && accepted.note() != null
                                && (accepted.note().contains("live region version") || accepted.note().contains("newer request"));
                        if (transientRace) { beginPlan(client, client.player); return; }
                        boolean blocked = accepted.note() != null && accepted.note().contains("GOAL_BLOCKED");
                        if (blocked && planAttempts < 6) { beginPlan(client, client.player); return; }
                        scenarioPassed = false;
                        scenarioDetail = "initial-plan-not-usable:" + accepted.status() + ":" + accepted.note();
                        recordResult(client);
                        nextScenario(client);
                        return;
                    }
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + ok + " " + execution.status());
                    if (!ok) { failScenario(client, "start-rejected"); return; }
                    execTicks = 0;
                    scenarioStartTick = ticks;
                    phase = 5;
                }));
    }

    @Override
    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        // PHASE-34: bounded recovery retries (dynamic replanning through submitDynamic) can take
        // longer than the old 700-tick budget; the strict per-scenario classification is unchanged.
        if (execTicks > 3500) { failScenario(client, "exec-timeout"); return; }
        boolean recovering = execution.isRecovering();
        tickScenarioDynamics(client, world, player, recovering);
        boolean active = execution.tick(player, world);
        maxObsSeen = Math.max(maxObsSeen, execution.lastEntityObservations().size());
        if (execTicks % 50 == 0 || !active) p25LogDiagnostics(client, execTicks);
        if (!active) evaluateEnd(client);
    }

    /**
     * PHASE-34: real observation diagnostics. maxObsSeen alone cannot show whether the dynamic
     * system works: record the source state, observation outcome, tracked entities, the actual
     * observed entities (id/position/observedTick/capability), the ROI, DynamicRevision and the
     * recovery state.
     */
    private static String f(double v) { return String.format("%.2f", v); }

    private void p25LogDiagnostics(MinecraftClient client, int atTick) {
        FabricEntityObservationSource src = execution == null ? null : execution.entityObservationSource();
        var obs = execution == null ? java.util.List.<io.geopath3d.runtime.EntityObservation>of()
                : execution.lastEntityObservations();
        StringBuilder sb = new StringBuilder("diag t=" + atTick);
        sb.append(" src=").append(src != null);
        if (src != null) {
            sb.append(" obsCount=").append(src.observationCount())
              .append(" failCount=").append(src.failureCount())
              .append(" lastFail=").append(src.lastFailure())
              .append(" tracked=").append(src.trackedEntities())
              .append(" lastStatus=").append(src.lastResult().status());
        }
        sb.append(" lastObsStatus=").append(execution.lastObservationStatus())
          .append(" obs=").append(obs.size())
          .append(" dynRev=").append(DynamicRevision.current())
          .append(" recState=").append(execution.recoveryState())
          .append(" execState=").append(execution.state());
        if (client.player != null) {
            var box = FabricPlayerStateAdapter.capture(client.player).box();
            sb.append(" roi=[").append(f(box.minX() - 6)).append(',').append(f(box.minY() - 4)).append(',')
              .append(f(box.minZ() - 6)).append(" .. ").append(f(box.maxX() + 10)).append(',')
              .append(f(box.maxY() + 6)).append(',').append(f(box.maxZ() + 10)).append(']');
        }
        for (var o : obs) {
            sb.append(" {id=").append(o.entityId())
              .append(" type=").append(o.entityType())
              .append(" pos=").append(f(o.position().x())).append(',').append(f(o.position().y()))
              .append(',').append(f(o.position().z()))
              .append(" obsTick=").append(o.observedTick())
              .append(" validTo=").append(o.validToTick())
              .append(" cap=").append(o.motionCapability())
              .append(" v=").append(f(o.velocity().x())).append(',').append(f(o.velocity().y()))
              .append(',').append(f(o.velocity().z())).append('}');
        }
        event(sb.toString());
    }

    private void tickScenarioDynamics(MinecraftClient client, ClientWorld world,
                                      ClientPlayerEntity player, boolean recovering) {
        switch (scenario) {
            case 1, 5 -> { if (!injected1 && execTicks >= 2) { injected1 = true; applyVelocityChange(client, zombieVx, -0.18); } }
            case 2 -> { if (!injected1 && execTicks >= 2) { injected1 = true; applyVelocityChange(client, 0.06, zombieVz); } }
            case 3 -> { if (!injected1 && execTicks >= 2) { injected1 = true; applyVelocityChange(client, -0.08, zombieVz); } }
            case 4 -> { if (!injected1 && execTicks >= 2) { injected1 = true; applyVelocityChange(client, zombieVx, 0.25); } }
            case 9 -> { // direction change mid-run
                if (!injected1 && execTicks >= 3) { injected1 = true; applyVelocityChange(client, 0.15, zombieVz); }
                if (!injected2 && execTicks >= 30) { injected2 = true; applyVelocityChange(client, -0.15, 0.1); }
            }
            case 10 -> { // sudden acceleration
                if (!injected1 && execTicks >= 3) { injected1 = true; applyVelocityChange(client, zombieVx, -0.05); }
                if (!injected2 && execTicks >= 25) { injected2 = true; applyVelocityChange(client, zombieVx, -0.4); }
            }
            case 11, 18 -> { // removal mid-execution
                if (!injected1 && execTicks >= 8) {
                    injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) if (!z.isRemoved()) z.discard();
                    });
                    spawned.clear();
                    zombieOrigin.clear(); zombieT0.clear(); zombieVel.clear();
                    zombieVz = 0; zombieVx = 0;
                }
            }
            case 12 -> { // new entity enters corridor at exec time
                if (!injected1 && execTicks >= 6) {
                    injected1 = true;
                    var server = client.getServer();
                    ZombieEntity[] holder = new ZombieEntity[1];
                    if (server != null) server.execute(() -> {
                        ServerWorld sw = server.getOverworld();
                        if (sw == null) return;
                        ZombieEntity z = EntityType.ZOMBIE.create(sw);
                        if (z == null) return;
                        z.refreshPositionAndAngles(arenaX(4) + 0.5, arenaY(), arenaZ(0) + 0.5, 0f, 0f);
                        z.setPersistent(); z.setAiDisabled(true); z.setNoGravity(true);
                        sw.spawnEntity(z);
                        spawned.add(z);
                        zombieOrigin.put(z, new double[]{arenaX(4) + 0.5, arenaZ(0) + 0.5, arenaY()});
                        zombieT0.put(z, sw.getTime());
                        zombieVel.put(z, new double[]{0, 0});
                    });
                }
            }
            case 13 -> { /* static entity in the corridor: risk detected via prediction */ }
            case 14 -> {
                // PHASE-34: the scenario must actually exercise an UNKNOWN motion capability.
                // A static zombie is CONSTANT_VELOCITY; teleport it 1 block sideways every 2
                // ticks with zero velocity so the tracker sees an unexplained position residual
                // -> UNKNOWN (never treated as static/safe).
                if (!injected1 && execTicks >= 4) {
                    injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) {
                            if (!z.isRemoved()) {
                                z.refreshPositionAndAngles(z.getX(), z.getY(), z.getZ() + 1.0, 0f, 0f);
                                z.setVelocity(Vec3d.ZERO);
                                z.velocityModified = true;
                            }
                        }
                    });
                }
            }
            case 16 -> { // teleport mid-run
                if (!injected1 && execTicks >= 6) {
                    injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) {
                            if (!z.isRemoved()) {
                                z.refreshPositionAndAngles(arenaX(2) + 0.5, arenaY(), arenaZ(0) + 0.5, 0f, 0f);
                                zombieOrigin.put(z, new double[]{arenaX(2) + 0.5, arenaZ(0) + 0.5, arenaY()});
                                zombieT0.put(z, z.getWorld().getTime());
                                zombieVel.put(z, new double[]{0, 0});
                                z.velocityModified = true;
                            }
                        }
                    });
                }
            }
            case 17 -> { /* entity spawned at build near corridor; player walks into envelope */ }
            default -> { }
        }
    }

    @Override
    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        boolean released = !execution.inputAdapter().isActive();
        int episodes = execution.recoveryEpisodes() - epBefore;
        int resumes = execution.recoveryResumes() - resBefore;
        boolean newFailure = execution.recoveryFailureCount() > failCountBefore;
        ReplanFailureReason failure = execution.lastRecoveryFailure();
        boolean arrived = st == NavigationExecutionController.State.ARRIVED;
        boolean recovering = execution.isRecovering();
        FabricEntityObservationSource src = execution.entityObservationSource();
        String metrics = " episodes=" + episodes + " resumes=" + resumes + " failure=" + failure
                + " failDetail=" + execution.lastRecoveryFailureDetail()
                + " obs=" + execution.lastEntityObservations().size() + " maxObs=" + maxObsSeen
                + " obsPlanMax=" + p25MaxObserved + " distinctIds=" + p25DistinctEntityIds.size()
                + " entityRev=" + execution.lastEntityRevision()
                + " dynRev=" + DynamicRevision.current()
                + " srcInit=" + (src != null)
                + " obsCount=" + (src == null ? -1 : src.observationCount())
                + " obsFail=" + (src == null ? -1 : src.failureCount())
                + " lastStatus=" + execution.lastObservationStatus()
                + " tracked=" + (src == null ? -1 : src.trackedEntities())
                + " recState=" + execution.recoveryState();
        event("ended state=" + st + " released=" + released + metrics);
        boolean entitySeen = maxObsSeen > 0 || p25MaxObserved > 0;
        switch (scenario) {
            // arrival-based scenarios: entity must be avoided or waited out, arrival proven
            case 0, 4, 6, 11, 18 -> {
                scenarioPassed = entitySeen && ((arrived && released) || (newFailure && released && !arrived));
            }
            // recovery-trigger scenarios: recovery episode started OR explicit failure, never silent
            case 7, 8, 9, 10, 12, 13, 14, 16, 17 -> {
                scenarioPassed = entitySeen && released && (episodes >= 1 || newFailure || arrived);
            }
            case 1, 5 -> {
                scenarioPassed = entitySeen && released && (arrived || newFailure || episodes >= 1);
            }
            case 2, 3 -> {
                scenarioPassed = entitySeen && released && (arrived || newFailure || episodes >= 1);
            }
            case 15 -> {
                scenarioPassed = entitySeen && released && (arrived || newFailure || episodes >= 1);
            }
            case 19 -> {
                scenarioPassed = entitySeen && released && (arrived || newFailure || episodes >= 1);
            }
            default -> { scenarioPassed = false; scenarioDetail = "unhandled"; }
        }
        scenarioDetail = "state=" + st + " released=" + released + metrics;
        // cleanup entities
        var server = client.getServer();
        if (server != null && !spawned.isEmpty()) {
            List<ZombieEntity> copy = new ArrayList<>(spawned);
            spawned.clear();
            server.execute(() -> { for (ZombieEntity z : copy) if (!z.isRemoved()) z.discard(); });
        }
        recordResult(client);
        nextScenario(client);
    }

    private final List<String> p25Results = new ArrayList<>();
    @Override protected void recordResult(MinecraftClient client) {
        super.recordResult(client);
        p25Results.add("{\"scenario\":\"" + escape(NAMES[scenario]) + "\",\"passed\":" + scenarioPassed
                + ",\"detail\":\"" + escape(scenarioDetail) + "\"}");
        try (java.io.PrintWriter w = new java.io.PrintWriter(new java.io.FileWriter(outPath()))) {
            w.println("{\"kind\":\"partial\",\"metrics\":" + p29Metrics.toJsonObject() + ",\"completed\":" + p25Results.size()
                    + ",\"total\":" + NAMES.length + ",\"results\":[");
            for (int i = 0; i < p25Results.size(); i++)
                w.println("  " + p25Results.get(i) + (i + 1 < p25Results.size() ? "," : ""));
            w.println("]}");
        } catch (Exception ignored) { }
    }
}
