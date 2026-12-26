package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.mob.ZombieEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.math.Vec3d;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * PHASE-27 P1-5 real-client acceptance (-Dgeopath3d.phase27=1): the 20 Phase-26 scenarios
 * (re-run) plus 8 new ones:
 *  20 wait_node_execution          — a proven WAIT segment is executed and the player arrives
 *  21 entity_changes_direction_in_wait — during WAIT the entity changes direction
 *  22 entity_disappears_in_wait    — during WAIT the entity disappears
 *  23 entity_teleports_in_wait     — during WAIT the entity teleports
 *  24 revision_change_before_publish — dynamic revision changes while the plan is being published
 *  25 revision_change_after_publish_before_start — revision changes between accept and start
 *  26 revision_change_during_recovery — revision changes while recovery replans
 *  27 low_frequency_observation     — observation cadence is slowed (every N ticks)
 *
 * Strict classification (counts and ratios are written to the artifact):
 *   ARRIVED_SAFE / WAITED_THEN_ARRIVED / DETOURED_AND_ARRIVED / SAFE_STOP /
 *   UNSUPPORTED_REJECTED / COLLISION_DETECTED / FALSE_PASS.
 *
 * "safe_wait" (index 6) must: execute a real WAIT (waitTicks > 0), stay stationary with ground
 * support during the wait, move afterwards, ARRIVE, and pass the independent server check with
 * serverCollisionTick == -1. SAFE_STOP does NOT count as wait success.
 */
public final class ClientPhase27Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase27") != null; }

    private static final String[] NAMES_P27 = {
            "static_entity_on_path", "crossing_path", "same_direction", "oncoming",
            "entity_leaves_path", "different_departure_time", "safe_wait", "unsafe_wait",
            "jump_arc_entity", "landing_entity", "direction_change", "sudden_acceleration",
            "entity_disappears", "new_entity_enters", "prediction_expired", "unknown_motion",
            "entity_teleport", "two_entities", "dynamic_plus_static", "plan_time_dynamic_change",
            "wait_node_execution", "entity_changes_direction_in_wait", "entity_disappears_in_wait",
            "entity_teleports_in_wait", "revision_change_before_publish",
            "revision_change_after_publish_before_start", "revision_change_during_recovery",
            "low_frequency_observation"
    };

    private final java.util.concurrent.ConcurrentLinkedQueue<ZombieEntity> spawned =
            new java.util.concurrent.ConcurrentLinkedQueue<>();
    private final java.util.Map<ZombieEntity, double[]> p27ZombieOrigin = new java.util.concurrent.ConcurrentHashMap<>();
    private final java.util.Map<ZombieEntity, Long> p27ZombieT0 = new java.util.concurrent.ConcurrentHashMap<>();
    private final java.util.Map<ZombieEntity, double[]> p27ZombieVel = new java.util.concurrent.ConcurrentHashMap<>();
    private int p27ExecTicks, p27PlanAttempts;
    private int p27EpBefore, p27ResBefore, p27FailBefore;
    private int p27ObservedNow, p27MaxObserved;
    private long p27RevisionStart, p27RevisionNow;
    private final Set<Long> p27DistinctEntityIds = new HashSet<>();
    private final List<String> p27Actions = new ArrayList<>();
    private boolean p27SafeStop, p27Injected1, p27Injected2, p27Injected3;
    private double p27ZombieVx, p27ZombieVz;
    private boolean p27Waited, p27Detoured;
    private long p27StartTick;
    private int p27WaitTicks, p27WaitMaxTicks, p27WaitMovingTicks, p27WaitNoSupportTicks;
    private boolean p27SawRecovery, p27SawUnsupported;
    private int p27LowFreqStride = 1, p27ObsTickCounter;
    private boolean p27Spawned;
    private String p27Classification = "";
    private long p27LastVersion = Long.MIN_VALUE;
    private int p27QuietTicks;
    /** PHASE-35: bounded wait before replanning after a start-gate rejection. */
    private int p27RetryWait;
    private final FabricEntityObservationSource observationSource =
            new FabricEntityObservationSource(3, 900, 0.02,
                    new EntityMotionTrackerConfigCustom(0.02, 0.08).config());

    /** Tracker config for the harness: tolerance for packet-timing velocity jitter (not teleport or drift). */
    private static final class EntityMotionTrackerConfigCustom {
        final io.geopath3d.runtime.EntityMotionTracker.Config config;
        EntityMotionTrackerConfigCustom(double velTol, double posTol) {
            config = new io.geopath3d.runtime.EntityMotionTracker.Config(3, posTol, 0.02, velTol, 0.12, 4.0, 3.0);
        }
        io.geopath3d.runtime.EntityMotionTracker.Config config() { return config; }
    }

    public ClientPhase27Acceptance() { NAMES = NAMES_P27.clone(); tickLimit = 200000; }

    /**
     * PHASE-27: a 1-block-wide corridor (walls at z=-3..-1 and z=1..3 for x=1..5, height 2)
     * forces the wait scenarios through the z=0 lane; a zombie crossing the lane at x=3 is the
     * only reason to WAIT (otherwise the planner would simply walk around it in the open arena).
     */
    private void buildCorridor(MinecraftClient client, double bx, double bz) {
        int bx0 = (int) Math.floor(bx), bz0 = (int) Math.floor(bz);
        for (int dx = 1; dx <= 5; dx++)
            for (int dz = -3; dz <= 3; dz++) {
                if (dz == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    placeBlock(client, bx0 + dx, arenaY() + dy, bz0 + dz, "stone");
            }
    }

    @Override protected boolean isEnabled() { return enabled(); }

    @Override
    public void tick(MinecraftClient client) {
        // PHASE-27: moving scenario zombies are driven on the server every client tick (also
        // during planning) so their motion is continuous from observation through execution.
        if (client.player != null && (client.player.isDead() || client.player.getHealth() <= 0f)) {
            client.player.requestRespawn();
        }
        if (isEnabled() && !finished && (p27ZombieVx != 0 || p27ZombieVz != 0)) driveZombies(client);
        // PHASE-35: keep the observation source fed while waiting for a plan / a retry. The
        // start gate revalidates the shifted schedule against a FRESH observation; multi-tick
        // gaps between the plan-time sample and the gate let a moving zombie be classified
        // UNKNOWN (20-tick horizon), so a plan starting with WAIT was correctly rejected.
        // Gate, planner, retry bound and assertions are unchanged.
        if (isEnabled() && !finished && client.world != null && client.player != null
                && phase != 2 && phase != 3 && phase != 5) {
            io.geopath3d.geometry.AABB roi = io.geopath3d.geometry.AABB.of(
                    centerX - 8, centerY - 6, centerZ - 8, centerX + 12, centerY + 8, centerZ + 8);
            observationSource.observeResult(client.world, io.geopath3d.runtime.TickClock.current(), roi);
        }
        if (isEnabled() && !finished && p27RetryWait > 0 && client.world != null && client.player != null) {
            if (--p27RetryWait == 0 && !finished) replanDynamicNow(client);
            return;
        }
        super.tick(client);
    }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase27.out", "phase27.json"); }

    @Override protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            resetScenarioCounters();
            // clean up previous scenario's entities & motion history (arena reset teleports the
            // player, so old histories/positions belong to a previous test)
            observationSource.clearMotionHistory();
            if (client.getServer() != null) {
                var server = client.getServer();
                final List<ZombieEntity> prev = new ArrayList<>(spawned);
                spawned.clear();
                server.execute(() -> {
                    ServerWorld sw = server.getOverworld();
                    if (sw == null) return;
                    for (ZombieEntity z : prev) if (!z.isRemoved()) z.discard();
                    // remove ambient mobs within the test arena so stray bees/sheep (insufficient
                    // history -> UNKNOWN) do not perturb the scenario's deterministic geometry.
                    var box = new net.minecraft.util.math.Box(centerX - 14, centerY - 4, centerZ - 14,
                            centerX + 14, centerY + 8, centerZ + 14);
                    for (var e : sw.getOtherEntities(null, box)) {
                        if (e instanceof net.minecraft.entity.mob.MobEntity || e instanceof net.minecraft.entity.passive.PassiveEntity) e.discard();
                    }
                    // PHASE-33: no natural hostile spawns and always daytime. The previous run
                    // reached night after ~16 min; a skeleton shot the player during scenario 14
                    // and the snapshot collection never completed (14/28 scenarios, partial).
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_MOB_SPAWNING).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.RANDOM_TICK_SPEED).set(0, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_FIRE_TICK).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_WEATHER_CYCLE).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_DAYLIGHT_CYCLE).set(false, server);
                    sw.setTimeOfDay(6000);
                });
            }
            if (execution != null && service != null) {
                execution.setRecoveryService(service);
                if (client.player != null) observationSource.registerSelf(client.player.getUuid());
                execution.setEntityObservationSource(observationSource);
                service.setEntityObservationSource(observationSource);
            }
            p27StartTick = ticks;
            FabricServerSampler.clearTracked();
            FabricServerSampler.startRecording();
            buildScenario(client, player);
            goal = new Vector3(centerX + 4.5, centerY, centerZ);
            return;
        }
        long v = source.environmentVersion();
        if (v != p27LastVersion) { p27LastVersion = v; p27QuietTicks = 0; } else p27QuietTicks++;
        // PHASE-33: longer global quiet window for the first scenario (fresh world startup).
        if (setupTicks < 12 || p27QuietTicks < (scenario == 0 ? 80 : 25)) return;
        // PHASE-27: wait-scenario zombies are spawned right before planning so the crossing
        // zombie is still ~4 blocks away at planStart and actually blocks the crossing window
        // (spawning at scenario start made it pass before planning began).
        if (setupTicks < 120 && !scenarioEntityObserved(client, world)) return;
        beginPlan(client, player);
    }

    private void resetScenarioCounters() {
        p27ExecTicks = 0; p27PlanAttempts = 0; p27RetryWait = 0;
        if (service != null) service.setDynamicMaxExpansions(6000);
        p27ObservedNow = 0; p27MaxObserved = 0;
        p27RevisionStart = DynamicRevision.current();
        p27RevisionNow = p27RevisionStart;
        p27DistinctEntityIds.clear();
        p27Actions.clear();
        p27SafeStop = false; p27Injected1 = false; p27Injected2 = false; p27Injected3 = false;
        p27ZombieVx = 0; p27ZombieVz = 0;
        p27Waited = false; p27Detoured = false;
        p27WaitTicks = 0; p27WaitMaxTicks = 0; p27WaitMovingTicks = 0; p27WaitNoSupportTicks = 0;
        p27SawRecovery = false; p27SawUnsupported = false;
        p27Classification = "";
        p27LastVersion = Long.MIN_VALUE; p27QuietTicks = 0;
        p27LowFreqStride = scenario == 27 ? 6 : 1;
        p27Spawned = false;
        p27ObsTickCounter = 0;
        p27Spawned = false;
        p27EpBefore = execution == null ? 0 : execution.recoveryEpisodes();
        p27ResBefore = execution == null ? 0 : execution.recoveryResumes();
        p27FailBefore = execution == null ? 0 : execution.recoveryFailureCount();
    }

    private boolean scenarioEntityObserved(MinecraftClient client, ClientWorld world) {
        if (scenario == 24 || scenario == 25 || scenario == 26) return true; // revision scenarios
        io.geopath3d.geometry.AABB roi = io.geopath3d.geometry.AABB.of(centerX - 8, centerY - 6, centerZ - 8,
                centerX + 12, centerY + 8, centerZ + 8);
        var res = observationSource.observeResult(world, io.geopath3d.runtime.TickClock.current(), roi);
        if (res.usableForPlanning() && !res.observations().isEmpty()) {
            p27MaxObserved = Math.max(p27MaxObserved, res.observations().size());
            for (var o : res.observations()) p27DistinctEntityIds.add(o.entityId());
            return true;
        }
        return false;
    }

    private void buildScenario(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        final double bx = arenaBaseX + 0.5, by = arenaBaseY, bz = arenaBaseZ + 0.5;
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            server.setDifficulty(net.minecraft.world.Difficulty.NORMAL, true);
            switch (scenario) {
                case 8, 9, 18 -> buildPlatform(client, bx, bz);
                case 6, 20, 21, 22, 23 -> buildCorridor(client, bx, bz);
                default -> { }
            }
        });
    }

    /** PHASE-27: spawn the scenario's initial zombies right after the snapshot collection. */
    private void spawnScenarioZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        final double bx = arenaBaseX + 0.5, by = arenaBaseY, bz = arenaBaseZ + 0.5;
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            server.setDifficulty(net.minecraft.world.Difficulty.NORMAL, true);
            switch (scenario) {
                case 0, 7, 10, 11, 14, 15, 16, 19, 27 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                case 1, 5 -> spawnAt(sw, bx + 3.0, by, bz + 4.0, 0, -0.16);
                case 2 -> spawnAt(sw, bx + 1.5, by, bz, 0.05, 0);
                case 3 -> spawnAt(sw, bx + 5.0, by, bz + 1.4, -0.06, 0);
                case 4 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0.20);
                case 8, 9, 18 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                case 12 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                case 13 -> { /* new entity enters at exec time */ }
                case 17 -> {
                    spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                    spawnAt(sw, bx + 5.0, by, bz + 1.0, 0, 0);
                }
                case 24, 25, 26 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                // PHASE-27: wait scenarios — a zombie crossing the 1-block lane at x=3 at the
                // time the player would cross; it leaves the lane afterwards, so WAIT is the
                // only safe plan.
                // PHASE-33: the old geometry (5.0 blocks away, vz=-0.10) crossed the lane at
                // tick ~45-50 after planStart — inside the 51-tick planning/publish latency —
                // so the first plan's WAIT:20 was already unnecessary by the time start() ran,
                // and the replan produced a plain WALK. New geometry: 5.5 blocks away at
                // vz=-0.20 (crosses the lane ~25 ticks after planStart and leaves it ~40 ticks
                // later). Verified in a pure-JVM model against the real planner + real
                // DynamicCollisionDetector + real DynamicAdapter: WAIT:20 is required, and the
                // shifted schedule stays safe for start delays of 10..90 ticks.
                case 6, 20, 21, 22, 23 -> spawnAt(sw, bx + 3.0, by, bz + 5.5, 0, -0.20);
                default -> { }
            }
        });
    }

    private void buildPlatform(MinecraftClient client, double bx, double bz) {
        int bx0 = (int) Math.floor(bx), bz0 = (int) Math.floor(bz);
        for (int dx = 2; dx <= 3; dx++)
            for (int dz = -1; dz <= 1; dz++)
                placeBlock(client, bx0 + dx, arenaY(), bz0 + dz, "stone");
    }

    private void spawnAt(ServerWorld sw, double x, double y, double z, double vx, double vz) {
        ZombieEntity zombie = EntityType.ZOMBIE.create(sw);
        if (zombie == null) return;
        zombie.refreshPositionAndAngles(x, y, z, 0f, 0f);
        zombie.setPersistent();
        zombie.setAiDisabled(true);
        zombie.setNoGravity(true);
        sw.spawnEntity(zombie);
        zombie.setVelocity(new Vec3d(vx, 0, vz));
        spawned.add(zombie);
        p27ZombieOrigin.put(zombie, new double[]{x, z, y});
        p27ZombieT0.put(zombie, sw.getTime());
        p27ZombieVel.put(zombie, new double[]{vx, vz});
        FabricServerSampler.track(zombie, 1L);
        p27ZombieVx = vx; p27ZombieVz = vz;
    }

    private void driveZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : spawned) {
                if (z.isRemoved() || !z.isAlive()) continue;
                double[] vel = p27ZombieVel.get(z);
                double[] origin = p27ZombieOrigin.get(z);
                Long t0 = p27ZombieT0.get(z);
                if (vel == null || origin == null || t0 == null) continue;
                if (vel[0] == 0 && vel[1] == 0) {
                    z.setVelocity(Vec3d.ZERO);
                    continue;
                }
                // PHASE-34: drive the zombie through the server's own entity physics (velocity
                // set every server tick, noGravity) instead of a per-tick position teleport.
                // Teleporting every tick produced packet-timing position jumps on the client
                // (observed residual 0.2-0.4 in one tick) that the motion tracker correctly
                // classified UNKNOWN, which intermittently broke safe_wait (run 51908435037:
                // "motion model not provable (UNKNOWN)" at the start gate). The velocity is
                // reset every tick before the entity tick, so the zombie still moves at the
                // configured constant velocity, but smoothly.
                z.setVelocity(new Vec3d(vel[0], 0, vel[1]));
                z.velocityModified = true;
            }
        });
    }

    /** Applies a new velocity anchored at the current position and server tick (continuous). */
    private void applyVelocityChange(MinecraftClient client, double vx, double vz) {
        p27ZombieVx = vx;
        p27ZombieVz = vz;
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : spawned) {
                if (z.isRemoved() || !z.isAlive()) continue;
                p27ZombieOrigin.put(z, new double[]{z.getX(), z.getZ(), z.getY()});
                p27ZombieT0.put(z, z.getWorld().getTime());
                p27ZombieVel.put(z, new double[]{vx, vz});
                z.setVelocity(new Vec3d(vx, 0, vz));
            }
        });
    }

    private void replanDynamicNow(MinecraftClient client) {
        if (collection == null || client.player == null) { beginPlan(client, client.player); return; }
        startPlayer = FabricPlayerStateAdapter.capture(client.player);
        goal = new Vector3(centerX + 4.5, centerY, centerZ);
        phase = 4;
        submitPlan(client);
    }

    @Override
    protected void extra(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!arenaBuilt) { arenaWait(client, player); return; }
        // PHASE-27: never run Phase-20 scenario-specific hooks (indices differ); phase 6 is only
        // used for the initial arena build.
        phase = 1;
    }

    @Override
    protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        boolean done = collection.collectSlice(512);
        if (!done) {
            if (collection.inconsistency() != null) beginPlan(client, player);
            return;
        }
        // PHASE-27: spawn the scenario zombies AFTER the snapshot collection so their motion is
        // deterministic from the first observed tick; wait for >=3 observed samples so the
        // tracker has real history (CONSTANT_VELOCITY) before planning.
        if (!p27Spawned) {
            p27Spawned = true;
            spawnScenarioZombies(client);
        }
        if (scenario != 13) {
            io.geopath3d.geometry.AABB roi = io.geopath3d.geometry.AABB.of(
                    centerX - 8, centerY - 6, centerZ - 8, centerX + 12, centerY + 8, centerZ + 8);
            var res = observationSource.observeResult(client.world, io.geopath3d.runtime.TickClock.current(), roi);
            if (res.usableForPlanning() && !res.observations().isEmpty()) {
                p27MaxObserved = Math.max(p27MaxObserved, res.observations().size());
                for (var o : res.observations()) p27DistinctEntityIds.add(o.entityId());
                p27ObsTickCounter++;
            }
            if (p27ObsTickCounter < 4) return;
        }
        phase = 4;
        submitPlan(client);
    }

    @Override
    protected void submitPlan(MinecraftClient client) {
        p27PlanAttempts++;
        final long epoch = FabricNavigationExecution.sessionEpoch();
        final int currentPhase = phase;
        final Vector3 currentGoal = goal;
        long nowTick = io.geopath3d.runtime.TickClock.current();
        // revision scenarios mutate the dynamic revision at specific pipeline points
        if (scenario == 24) {
            // change revision while the plan is being published (worker already started)
            client.execute(() -> {
                try { Thread.sleep(5); } catch (InterruptedException ignored) { }
                DynamicRevision.bump();
            });
        }
        service.submitDynamic(collection, startPlayer, currentGoal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000),
                client.world, nowTick)
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    if (epoch != FabricNavigationExecution.sessionEpoch()) return;
                    if (phase != currentPhase && phase != 4) return;
                    if (scenario == 25) DynamicRevision.bump(); // change after publish, before start
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()),
                            DynamicRevision.current());
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    var planObs = service.lastDynamicObservations();
                    StringBuilder unk = new StringBuilder();
                    for (var o : planObs) if ("UNKNOWN".equals(o.model())) unk.append(o.entityType()).append(':').append(o.unknownReason()).append(';');
                    if (unk.length() > 0) event("UNKNOWN obs reasons: " + unk);
                    p27MaxObserved = Math.max(p27MaxObserved, planObs.size());
                    for (var o : planObs) p27DistinctEntityIds.add(o.entityId());
                    if (accepted.status() == io.geopath3d.runtime.NavigationCoordinator.Status.REJECTED
                            && accepted.note() != null
                            && (accepted.note().contains("UNKNOWN") || accepted.note().contains("not provable")
                                || accepted.note().contains("motion model"))) {
                        p27SawUnsupported = true;
                    }
                    if (!accepted.usable()) {
                        boolean transientRace = p27PlanAttempts < 6 && accepted.note() != null
                                && (accepted.note().contains("live region version") || accepted.note().contains("newer request"));
                        if (transientRace) { replanDynamicNow(client); return; }
                        boolean blocked = accepted.note() != null && accepted.note().contains("GOAL_BLOCKED");
                        if (blocked && p27PlanAttempts < 6) { replanDynamicNow(client); return; }
                        if (accepted.note() != null && (accepted.note().contains("dynamic revision")
                                || accepted.note().contains("dynamic") || accepted.note().contains("UNKNOWN")
                                || accepted.note().contains("blocked") || accepted.note().contains("collision"))) {
                            p27SafeStop = true;
                            p27Classification = p27SawUnsupported ? "UNSUPPORTED_REJECTED" : "SAFE_STOP";
                            evaluateScenario(client, "plan-rejected:" + accepted.note());
                            return;
                        }
                        p27Classification = "SAFE_STOP";
                        p27SafeStop = true;
                        evaluateScenario(client, "plan-not-usable:" + accepted.note());
                        return;
                    }
                    if (accepted.timedPath() != null) {
                        StringBuilder sb = new StringBuilder("timeline planCompleteAbs="
                                + io.geopath3d.runtime.TickClock.current()
                                + " obsTick=" + service.lastDynamicObservedTick()
                                + " windowEnd=" + service.lastDynamicWindowEnd()
                                + " planStart=" + accepted.timedPath().planStartTick()
                                + " arrival=" + accepted.timedPath().arrivalTick()
                                + " waitTicks=" + accepted.timedPath().waitTicks()
                                + " steps=");
                        for (var st : accepted.timedPath().steps())
                            sb.append(st.action().kind()).append(':').append(st.ticks())
                              .append('@').append(st.startTick()).append(' ');
                        event(sb.toString());
                    }
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision(),
                            accepted.timedPath(), accepted.dynamicRevision());
                    event("start=" + ok + " " + execution.status() + " nowAbs="
                            + io.geopath3d.runtime.TickClock.current()
                            + " planStart=" + (accepted.timedPath() == null ? -1 : accepted.timedPath().planStartTick())
                            + " shift=" + (accepted.timedPath() == null ? -1
                                : io.geopath3d.runtime.TickClock.current() - accepted.timedPath().planStartTick())
                            + " obsTick=" + service.lastDynamicObservedTick());
                    if (!ok) {
                        String st = execution.status() == null ? "" : execution.status();
                        boolean retryable = (st.contains("shifted schedule") || st.contains("plan schedule expired")
                                || st.contains("dynamic revision")) && p27PlanAttempts < 5;
                        if (retryable) {
                            event("start-rejected retry " + p27PlanAttempts + ": " + st);
                            var src = execution == null ? null : execution.entityObservationSource();
                            if (src != null && src.lastResult() != null) {
                                for (var o : src.lastResult().observations())
                                    event("gate obs id=" + o.entityId() + " model=" + o.model()
                                            + " reason=" + o.unknownReason() + " obsTick=" + o.observedTick()
                                            + " validTo=" + o.validToTick());
                            }
                            // PHASE-35: wait a few real observation ticks so the tracker can
                            // rebuild history after a transient UNKNOWN before the next attempt.
                            p27RetryWait = 8;
                            return;
                        }
                        failScenario(client, "start-rejected:" + st);
                        return;
                    }
                    p27ExecTicks = 0;
                    phase = 5;
                }));
    }

    @Override
    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        p27ExecTicks++;
        if (p27ExecTicks > 900) {
            // Budget exhausted while still executing (recovery churn): stop safely and classify
            // honestly instead of dropping the scenario with no classification.
            execution.release();
            p27SafeStop = execution.state() != NavigationExecutionController.State.ARRIVED;
            evaluateScenario(client, "exec-budget-exhausted");
            return;
        }
        p27ObservedNow = execution.lastEntityObservations().size();
        p27MaxObserved = Math.max(p27MaxObserved, p27ObservedNow);
        for (var o : execution.lastEntityObservations()) p27DistinctEntityIds.add(o.entityId());
        p27RevisionNow = execution.lastEntityRevision();
        var cur = execution.currentAction();
        if (cur != null) {
            String kind = cur.kind().name();
            if (p27Actions.isEmpty() || !p27Actions.get(p27Actions.size() - 1).equals(kind)) p27Actions.add(kind);
            if (cur.kind() == io.geopath3d.action.ActionKind.WAIT) {
                p27Waited = true;
                p27WaitTicks++;
                p27WaitMaxTicks = Math.max(p27WaitMaxTicks, cur.ticks());
                // during the wait the player must stay stationary on the ground
                if (player.getVelocity().horizontalLengthSquared() > 1e-4 || !player.isOnGround())
                    p27WaitMovingTicks++;
                PlayerState waitPs = FabricPlayerStateAdapter.capture(player);
                if (!io.geopath3d.runtime.LocalSupportQuery.isSupported(source, waitPs))
                    p27WaitNoSupportTicks++;
            }
        }
        if (execution.isRecovering()) p27SawRecovery = true;
        tickScenarioDynamics(client, world, player);
        boolean active = execution.tick(player, world);
        if (!active) {
            p27SafeStop = !(execution.state() == NavigationExecutionController.State.ARRIVED);
            p27ObservedNow = execution.lastEntityObservations().size();
            p27MaxObserved = Math.max(p27MaxObserved, p27ObservedNow);
            p27RevisionNow = execution.lastEntityRevision();
            evaluateScenario(client, null);
        }
    }

    private void tickScenarioDynamics(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        switch (scenario) {
            case 1, 5 -> { if (!p27Injected1 && p27ExecTicks >= 2) { p27Injected1 = true; applyVelocityChange(client, p27ZombieVx, -0.18); } }
            case 2 -> { if (!p27Injected1 && p27ExecTicks >= 2) { p27Injected1 = true; applyVelocityChange(client, 0.06, p27ZombieVz); } }
            case 3 -> { if (!p27Injected1 && p27ExecTicks >= 2) { p27Injected1 = true; applyVelocityChange(client, -0.08, p27ZombieVz); } }
            case 4 -> { if (!p27Injected1 && p27ExecTicks >= 2) { p27Injected1 = true; applyVelocityChange(client, p27ZombieVx, 0.25); } }
            case 10 -> {
                if (!p27Injected1 && p27ExecTicks >= 3) { p27Injected1 = true; applyVelocityChange(client, 0.15, p27ZombieVz); }
                if (!p27Injected2 && p27ExecTicks >= 30) { p27Injected2 = true; applyVelocityChange(client, -0.15, 0.1); }
            }
            case 11 -> {
                if (!p27Injected1 && p27ExecTicks >= 3) { p27Injected1 = true; applyVelocityChange(client, p27ZombieVx, -0.05); }
                if (!p27Injected2 && p27ExecTicks >= 25) { p27Injected2 = true; applyVelocityChange(client, p27ZombieVx, -0.4); }
            }
            case 12 -> {
                if (!p27Injected1 && p27ExecTicks >= 8) {
                    p27Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> { for (ZombieEntity z : spawned) if (!z.isRemoved()) z.discard(); });
                    spawned.clear();
                    p27ZombieVx = 0; p27ZombieVz = 0;
                }
            }
            case 13 -> {
                if (!p27Injected1 && p27ExecTicks >= 6) {
                    p27Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        ServerWorld sw = server.getOverworld();
                        if (sw == null) return;
                        ZombieEntity z = EntityType.ZOMBIE.create(sw);
                        if (z == null) return;
                        z.refreshPositionAndAngles(arenaBaseX + 4.5, arenaBaseY, arenaBaseZ + 0.5, 0f, 0f);
                        z.setPersistent(); z.setAiDisabled(true);
                        sw.spawnEntity(z);
                        spawned.add(z);
                        FabricServerSampler.track(z, 2L);
                    });
                }
            }
            case 16 -> {
                if (!p27Injected1 && p27ExecTicks >= 6) {
                    p27Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) {
                            if (!z.isRemoved()) {
                                z.refreshPositionAndAngles(arenaBaseX + 2.5, arenaBaseY, arenaBaseZ + 0.5, 0f, 0f);
                                p27ZombieOrigin.put(z, new double[]{arenaBaseX + 2.5, arenaBaseZ + 0.5, arenaBaseY});
                                p27ZombieT0.put(z, z.getWorld().getTime());
                                z.velocityModified = true;
                            }
                        }
                    });
                }
            }
            // PHASE-27 new scenarios
            case 21 -> { // direction change during WAIT
                if (!p27Injected1 && p27Waited && p27ExecTicks >= 4) { p27Injected1 = true; applyVelocityChange(client, p27ZombieVx, 0.18); }
                if (!p27Injected2 && p27Injected1 && p27ExecTicks >= 10) { p27Injected2 = true; applyVelocityChange(client, 0.15, p27ZombieVz); }
            }
            case 22 -> { // entity disappears during WAIT
                if (!p27Injected1 && p27Waited) {
                    p27Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> { for (ZombieEntity z : spawned) if (!z.isRemoved()) z.discard(); });
                    spawned.clear();
                    p27ZombieVx = 0; p27ZombieVz = 0;
                }
            }
            case 23 -> { // entity teleports during WAIT
                if (!p27Injected1 && p27Waited) {
                    p27Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) {
                            if (!z.isRemoved()) {
                                z.refreshPositionAndAngles(arenaBaseX + 2.5, arenaBaseY, arenaBaseZ + 0.5, 0f, 0f);
                                p27ZombieOrigin.put(z, new double[]{arenaBaseX + 2.5, arenaBaseZ + 0.5, arenaBaseY});
                                p27ZombieT0.put(z, z.getWorld().getTime());
                                z.velocityModified = true;
                            }
                        }
                    });
                }
            }
            case 26 -> { // revision changes during recovery replanning
                if (!p27Injected1 && p27SawRecovery) {
                    p27Injected1 = true;
                    DynamicRevision.bump();
                }
            }
            default -> { }
        }
    }

    private void evaluateScenario(MinecraftClient client, String note) {
        NavigationExecutionController.State st = execution.state();
        boolean released = !execution.inputAdapter().isActive();
        int episodes = execution.recoveryEpisodes() - p27EpBefore;
        int resumes = execution.recoveryResumes() - p27ResBefore;
        boolean newFailure = execution.recoveryFailureCount() > p27FailBefore;
        boolean arrived = st == NavigationExecutionController.State.ARRIVED;
        FabricServerSampler.stopRecording();
        long collisionTick = FabricServerSampler.firstCollisionTick();
        boolean entitySeen = p27MaxObserved > 0;
        boolean safeStopped = newFailure || episodes >= 1 || p27SafeStop;
        String cls;
        if (collisionTick >= 0) {
            cls = (arrived && released) || !safeStopped ? "FALSE_PASS" : "COLLISION_DETECTED";
        } else if (note != null && note.startsWith("plan-rejected")) {
            cls = p27SawUnsupported ? "UNSUPPORTED_REJECTED" : "SAFE_STOP";
        } else if (arrived && released) {
            boolean waited = p27Actions.contains("WAIT") || p27Waited;
            boolean detoured = p27Detoured;
            cls = waited ? "WAITED_THEN_ARRIVED" : (detoured ? "DETOURED_AND_ARRIVED" : "ARRIVED_SAFE");
        } else if (p27SawUnsupported) {
            cls = "UNSUPPORTED_REJECTED";
        } else if (newFailure || episodes >= 1 || p27SafeStop) {
            cls = "SAFE_STOP";
        } else {
            cls = "COLLISION_DETECTED";
        }
        p27Classification = cls;
        boolean pass;
        boolean noCollision = collisionTick < 0;
        switch (scenario) {
            case 0, 4, 12 -> pass = entitySeen && noCollision && (cls.equals("ARRIVED_SAFE")
                    || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("DETOURED_AND_ARRIVED")
                    || cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED"));
            case 1, 5 -> pass = entitySeen && noCollision && (cls.equals("ARRIVED_SAFE")
                    || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("DETOURED_AND_ARRIVED")
                    || cls.equals("SAFE_STOP"));
            case 2, 3 -> pass = entitySeen && noCollision && (cls.equals("ARRIVED_SAFE")
                    || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("DETOURED_AND_ARRIVED")
                    || cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED"));
            // PHASE-27 strict safe_wait: real WAIT executed, stationary on support, arrived, no collision
            case 6 -> pass = entitySeen && noCollision && cls.equals("WAITED_THEN_ARRIVED")
                    && p27WaitTicks > 0 && p27WaitMovingTicks == 0 && p27WaitNoSupportTicks == 0;
            case 7 -> pass = entitySeen && noCollision && (cls.equals("SAFE_STOP")
                    || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("UNSUPPORTED_REJECTED")
                    || cls.equals("ARRIVED_SAFE") || cls.equals("DETOURED_AND_ARRIVED"));
            case 8, 9, 10, 11, 13, 14, 15, 16, 17 -> pass = entitySeen && noCollision
                    && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED")
                        || cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("COLLISION_DETECTED"));
            case 18, 19 -> pass = entitySeen && noCollision && !cls.equals("FALSE_PASS");
            // PHASE-27 new scenarios
            case 20 -> pass = entitySeen && noCollision && cls.equals("WAITED_THEN_ARRIVED")
                    && p27WaitTicks > 0;
            case 21 -> pass = entitySeen && noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("ARRIVED_SAFE") || cls.equals("UNSUPPORTED_REJECTED"));
            case 22 -> pass = entitySeen && noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("ARRIVED_SAFE") || cls.equals("DETOURED_AND_ARRIVED"));
            case 23 -> pass = entitySeen && noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED")
                        || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("ARRIVED_SAFE"));
            case 24, 25 -> pass = noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED")
                        || cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED"));
            case 26 -> pass = noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("ARRIVED_SAFE")
                        || cls.equals("WAITED_THEN_ARRIVED") || cls.equals("UNSUPPORTED_REJECTED"));
            case 27 -> pass = entitySeen && noCollision && !cls.equals("FALSE_PASS")
                    && (cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("SAFE_STOP")
                        || cls.equals("UNSUPPORTED_REJECTED"));
            default -> pass = false;
        }
        if (scenario == 17) pass = pass && p27DistinctEntityIds.size() >= 2;
        scenarioPassed = pass;
        scenarioDetail = "classification=" + cls + " state=" + st + " released=" + released
                + " entitySeen=" + entitySeen + " distinctIds=" + p27DistinctEntityIds.size()
                + " maxObs=" + p27MaxObserved + " actions=" + p27Actions
                + " waitTicks=" + p27WaitTicks + " waitMax=" + p27WaitMaxTicks
                + " waitMoving=" + p27WaitMovingTicks + " waitNoSupport=" + p27WaitNoSupportTicks
                + " episodes=" + episodes + " resumes=" + resumes + " fail=" + newFailure
                + " execTicks=" + p27ExecTicks + " planStart=" + p27StartTick
                + " dynRisk=" + execution.lastDynamicRisk()
                + " serverCollisionTick=" + collisionTick + " serverSamples=" + FabricServerSampler.sampleCount()
                + (note == null ? "" : " note=" + note);
        event("ended " + scenarioDetail);
        var server = client.getServer();
        if (server != null && !spawned.isEmpty()) {
            List<ZombieEntity> copy = new ArrayList<>(spawned);
            spawned.clear();
            server.execute(() -> { for (ZombieEntity z : copy) if (!z.isRemoved()) z.discard(); });
        }
        recordResult(client);
        nextScenario(client);
    }

    private final List<String> p27Results = new ArrayList<>();
    private final java.util.Map<String, Integer> p27ClassCounts = new java.util.LinkedHashMap<>();

    @Override protected void recordResult(MinecraftClient client) {
        super.recordResult(client);
        p27ClassCounts.merge(p27Classification == null || p27Classification.isEmpty() ? "UNKNOWN" : p27Classification,
                1, Integer::sum);
        p27Results.add("{\"scenario\":\"" + escape(NAMES[scenario]) + "\",\"passed\":" + scenarioPassed
                + ",\"classification\":\"" + escape(p27Classification) + "\",\"detail\":\""
                + escape(scenarioDetail) + "\"}");
        StringBuilder summary = new StringBuilder("{\"kind\":\"partial\",\"completed\":" + p27Results.size()
                + ",\"total\":" + NAMES.length + ",\"classifications\":{");
        boolean first = true;
        for (var e : p27ClassCounts.entrySet()) {
            if (!first) summary.append(',');
            first = false;
            summary.append("\"").append(e.getKey()).append("\":").append(e.getValue());
        }
        summary.append("},\"results\":[\n");
        for (int i = 0; i < p27Results.size(); i++)
            summary.append("  ").append(p27Results.get(i)).append(i + 1 < p27Results.size() ? ",\n" : "\n");
        summary.append("],\n\"events\":[\n");
        for (int i = 0; i < events.size(); i++)
            summary.append("  \"").append(escape(events.get(i))).append("\"").append(i + 1 < events.size() ? ",\n" : "\n");
        summary.append("]}");
        try (java.io.PrintWriter w = new java.io.PrintWriter(new java.io.FileWriter(outPath()))) {
            w.println(summary);
        } catch (Exception ignored) { }
    }
}
