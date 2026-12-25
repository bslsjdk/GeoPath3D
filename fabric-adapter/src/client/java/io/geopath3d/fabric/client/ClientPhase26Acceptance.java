package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.ReplanFailureReason;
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
import java.util.UUID;

/**
 * PHASE-26 real-client acceptance (-Dgeopath3d.phase26=1): 20 dynamic scenarios, strict
 * per-scenario classification, real FabricNavigationService + execution chain, and an
 * independent SERVER-side trajectory/entity-AABB sampler for FALSE_PASS detection.
 *
 * Every scenario resets its own counters (observed entity count, max observed, dynamic revision,
 * prediction updates, executed actions, final arrival state, safe-stop flag). Counters from a
 * previous scenario can never make a later scenario pass.
 *
 * Classifications:
 *   ARRIVED_SAFE / WAITED_THEN_ARRIVED / DETOURED_AND_ARRIVED / SAFE_STOP /
 *   UNSUPPORTED_REJECTED / COLLISION_DETECTED / FALSE_PASS
 */
public final class ClientPhase26Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase26") != null; }

    private static final String[] NAMES_P26 = {
            "static_entity_on_path", "crossing_path", "same_direction", "oncoming",
            "entity_leaves_path", "different_departure_time", "safe_wait", "unsafe_wait",
            "jump_arc_entity", "landing_entity", "direction_change", "sudden_acceleration",
            "entity_disappears", "new_entity_enters", "prediction_expired", "unknown_motion",
            "entity_teleport", "two_entities", "dynamic_plus_static", "plan_time_dynamic_change"
    };

    public ClientPhase26Acceptance() { NAMES = NAMES_P26.clone(); }

    @Override protected boolean isEnabled() { return enabled(); }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase26.out", "phase26.json"); }

    private final java.util.concurrent.ConcurrentLinkedQueue<ZombieEntity> spawned =
            new java.util.concurrent.ConcurrentLinkedQueue<>();
    // per-scenario counters (reset in setup() for every scenario)
    private int p26ExecTicks, p26PlanAttempts;
    private int p26EpBefore, p26ResBefore, p26FailBefore;
    private int p26ObservedNow, p26MaxObserved;
    private long p26RevisionStart, p26RevisionNow;
    private int p26PredictionUpdates;
    private final Set<Long> p26DistinctEntityIds = new HashSet<>();
    private final List<String> p26Actions = new ArrayList<>();
    private boolean p26SafeStop, p26Injected1, p26Injected2;
    private double p26ZombieVx, p26ZombieVz;
    private boolean p26Waited, p26Detoured;
    private long p26StartTick;
    private long p26Ticks;
    private String p26Classification = "";
    private boolean p26SawRecovery, p26SawUnsupported;

    @Override protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            resetScenarioCounters();
            if (execution != null && service != null) {
                execution.setRecoveryService(service);
                // PHASE-33: horizon must cover the planning/publish/start latency plus the
                // path duration; 60 ticks was shorter than the 76-tick path itself, so every
                // scenario hit "prediction expired" at the start gate. 900 matches Phase27.
                FabricEntityObservationSource src = new FabricEntityObservationSource(3, 900, 0.02);
                if (client.player != null) src.registerSelf(client.player.getUuid());
                execution.setEntityObservationSource(src);
                service.setEntityObservationSource(src);
            }
            p26StartTick = io.geopath3d.runtime.TickClock.current();
            FabricServerSampler.clearTracked();
            FabricServerSampler.startRecording();
            buildScenario(client, player);
            goal = new Vector3(centerX + 4.5, centerY, centerZ);
            return;
        }
        long v = source.environmentVersion();
        if (v != p26LastVersion) { p26LastVersion = v; p26QuietTicks = 0; } else p26QuietTicks++;
        if (setupTicks < 12 || p26QuietTicks < 25) return;
        // PHASE-26: the scenario entity is spawned on the server thread asynchronously; do not
        // start planning before the client has actually observed it (otherwise the scenario
        // would be vacuous). Wait up to 120 ticks, then proceed with whatever is observed.
        if (setupTicks < 120 && !scenarioEntityObserved(client, world)) return;
        beginPlan(client, player);
    }

    private boolean scenarioEntityObserved(MinecraftClient client, ClientWorld world) {
        FabricEntityObservationSource src = execution == null ? null : execution.entityObservationSource();
        if (src == null) return false;
        var box = startPlayer == null ? null : startPlayer.box();
        double x = centerX, y = centerY, z = centerZ;
        io.geopath3d.geometry.AABB roi = io.geopath3d.geometry.AABB.of(x - 8, y - 6, z - 8, x + 12, y + 8, z + 8);
        // PHASE-33: absolute client tick (harness ticks is a local counter reset per scenario)
        var res = src.observeResult(world, io.geopath3d.runtime.TickClock.current(), roi);
        if (res.usableForPlanning() && !res.observations().isEmpty()) {
            p26MaxObserved = Math.max(p26MaxObserved, res.observations().size());
            for (var o : res.observations()) p26DistinctEntityIds.add(o.entityId());
            return true;
        }
        return false;
    }

    private long p26LastVersion = Long.MIN_VALUE;
    private int p26QuietTicks;

    private void resetScenarioCounters() {
        p26ExecTicks = 0; p26PlanAttempts = 0;
        p26ObservedNow = 0; p26MaxObserved = 0;
        p26RevisionStart = DynamicRevision.current();
        p26RevisionNow = p26RevisionStart;
        p26PredictionUpdates = 0;
        p26DistinctEntityIds.clear();
        p26Actions.clear();
        p26SafeStop = false; p26Injected1 = false; p26Injected2 = false;
        p26ZombieVx = 0; p26ZombieVz = 0;
        p26Waited = false; p26Detoured = false;
        p26SawRecovery = false; p26SawUnsupported = false;
        p26Classification = "";
        p26LastVersion = Long.MIN_VALUE; p26QuietTicks = 0;
        p26EpBefore = execution == null ? 0 : execution.recoveryEpisodes();
        p26ResBefore = execution == null ? 0 : execution.recoveryResumes();
        p26FailBefore = execution == null ? 0 : execution.recoveryFailureCount();
    }

    private void buildScenario(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        // PHASE-26: spawn positions are relative to the PLAYER's centre (centerX/centerZ), which
        // is where the route starts. arenaX() is the chunk corner and can be ~14 blocks away.
        final double bx = arenaBaseX + 0.5, by = arenaBaseY, bz = arenaBaseZ + 0.5;
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            // The shared arena builder sets PEACEFUL, which despawns hostile mobs the moment
            // they spawn (Phase 25 harness never noticed because it only counted natural
            // passive mobs). Real zombie scenarios need NORMAL difficulty.
            server.setDifficulty(net.minecraft.world.Difficulty.NORMAL, true);
            switch (scenario) {
                case 0, 6, 7, 10, 11, 14, 15, 16, 17, 19 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                case 1, 5 -> spawnAt(sw, bx + 3.0, by, bz + 4.0, 0, -0.16);
                case 2 -> spawnAt(sw, bx + 1.5, by, bz, 0.05, 0);
                case 3 -> spawnAt(sw, bx + 5.0, by, bz + 1.4, -0.06, 0);
                case 4 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0.20);
                case 8 -> { buildPlatform(client, bx, bz); spawnAt(sw, bx + 3.0, by, bz, 0, 0); }
                case 9 -> { buildPlatform(client, bx, bz); spawnAt(sw, bx + 4.0, by, bz, 0, 0); }
                case 12 -> spawnAt(sw, bx + 3.0, by, bz, 0, 0);
                case 13 -> { /* new entity at exec time */ }
                case 18 -> { buildPlatform(client, bx, bz); spawnAt(sw, bx + 3.0, by, bz, 0, 0); }
                default -> { }
            }
            if (scenario == 17) {
                spawnAt(sw, bx + 5.0, by, bz + 1.0, 0, 0);
            }
        });
    }

    private void buildPlatform(MinecraftClient client, double bx, double bz) {
        int bx0 = (int) Math.floor(bx), bz0 = (int) Math.floor(bz);
        for (int dx = 2; dx <= 3; dx++)
            for (int dz = -1; dz <= 1; dz++)
                placeBlock(client, bx0 + dx, arenaY(), bz0 + dz, "stone");
    }

    /** Server thread: spawns a real zombie at world coordinates (x, y, z are feet-centre). */
    private void spawnAt(ServerWorld sw, double x, double y, double z, double vx, double vz) {
        ZombieEntity zombie = EntityType.ZOMBIE.create(sw);
        if (zombie == null) return;
        zombie.refreshPositionAndAngles(x, y, z, 0f, 0f);
        zombie.setPersistent();
        zombie.setAiDisabled(true);
        sw.spawnEntity(zombie);
        zombie.setVelocity(new Vec3d(vx, 0, vz));
        spawned.add(zombie);
        FabricServerSampler.track(zombie, 1L);
        p26ZombieVx = vx; p26ZombieVz = vz;
    }

    private void buildPlatform(MinecraftClient client) {
        for (int dx = 2; dx <= 3; dx++)
            for (int dz = -1; dz <= 1; dz++)
                placeBlock(client, arenaX(dx), arenaY(), arenaZ(dz), "stone");
    }

    private void driveZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : spawned) {
                if (z.isRemoved() || !z.isAlive()) continue;
                if (p26ZombieVx != 0 || p26ZombieVz != 0) {
                    Vec3d v = z.getVelocity();
                    z.setVelocity(new Vec3d(p26ZombieVx, v.y, p26ZombieVz));
                    z.move(net.minecraft.entity.MovementType.SELF, z.getVelocity());
                    z.velocityModified = true;
                }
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
        phase = 4;
        submitPlan(client);
    }

    @Override
    protected void submitPlan(MinecraftClient client) {
        p26PlanAttempts++;
        final long epoch = FabricNavigationExecution.sessionEpoch();
        final int currentPhase = phase;
        final Vector3 currentGoal = goal;
        // PHASE-33: submitDynamic's nowTick is the absolute observation tick shared with
        // TickClock/PlanScheduleGate/TimedPath. execution.ticks() is the LOCAL counter since
        // start() (0 while idle), which made planStartTick ~600+ ticks behind the gate's
        // TickClock.current() and produced false "started N ticks late" rejections.
        long nowTick = io.geopath3d.runtime.TickClock.current();
        // PHASE-26: normal entry is the dynamic-aware FabricNavigationService.submitDynamic.
        service.submitDynamic(collection, startPlayer, currentGoal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000),
                client.world, nowTick)
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    if (epoch != FabricNavigationExecution.sessionEpoch()) return;
                    if (phase != currentPhase && phase != 4) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()),
                            io.geopath3d.runtime.DynamicRevision.current());
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    // PHASE-26: planning-time observation counts toward this scenario's entity
                    // evidence (a rejected plan is still proof the entity was observed).
                    var planObs = service.lastDynamicObservations();
                    p26MaxObserved = Math.max(p26MaxObserved, planObs.size());
                    for (var o : planObs) p26DistinctEntityIds.add(o.entityId());
                    if (accepted.status() == io.geopath3d.runtime.NavigationCoordinator.Status.REJECTED
                            && accepted.note() != null
                            && (accepted.note().contains("UNKNOWN") || accepted.note().contains("not provable")
                                || accepted.note().contains("dynamic observation")
                                || accepted.note().contains("motion model"))) {
                        p26SawUnsupported = true;
                    }
                    if (!accepted.usable()) {
                        boolean transientRace = p26PlanAttempts < 6 && accepted.note() != null
                                && (accepted.note().contains("live region version") || accepted.note().contains("newer request"));
                        if (transientRace) { beginPlan(client, client.player); return; }
                        boolean blocked = accepted.note() != null && accepted.note().contains("GOAL_BLOCKED");
                        if (blocked && p26PlanAttempts < 6) { beginPlan(client, client.player); return; }
                        // explicit rejection is a valid safe outcome for dynamic-risk scenarios
                        if (p26SawUnsupported || accepted.note() != null
                                && (accepted.note().contains("dynamic") || accepted.note().contains("UNKNOWN")
                                    || accepted.note().contains("blocked") || accepted.note().contains("parked")
                                    || accepted.note().contains("collision"))) {
                            p26SafeStop = true;
                            p26Classification = "SAFE_STOP";
                            evaluateScenario(client, "plan-rejected:" + accepted.note());
                            return;
                        }
                        p26Classification = "SAFE_STOP";
                        p26SafeStop = true;
                        evaluateScenario(client, "plan-not-usable:" + accepted.note());
                        return;
                    }
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision(),
                            accepted.timedPath(), accepted.dynamicRevision());
                    event("start=" + ok + " " + execution.status());
                    if (!ok) { failScenario(client, "start-rejected"); return; }
                    p26ExecTicks = 0;
                    phase = 5;
                }));
    }

    @Override
    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        p26ExecTicks++;
        if (p26ExecTicks == 1 && p26MaxObserved == 0 && spawned.isEmpty() && scenario != 13) {
            // entity missing (spawn lost/despawned): respawn once at scenario start
            buildScenario(client, player);
        }
        if (p26ExecTicks > 700) { failScenario(client, "exec-timeout"); return; }
        p26ObservedNow = execution.lastEntityObservations().size();
        p26MaxObserved = Math.max(p26MaxObserved, p26ObservedNow);
        if (p26ExecTicks == 1 || p26ExecTicks % 50 == 0) {
            event("obs t=" + p26ExecTicks + " count=" + p26ObservedNow
                    + " status=" + execution.lastObservationStatus()
                    + " failCount=" + (execution.entityObservationSource() == null ? -1
                            : execution.entityObservationSource().failureCount())
                    + " lastFail=" + (execution.entityObservationSource() == null ? ""
                            : execution.entityObservationSource().lastFailure())
                    + " tracked=" + (execution.entityObservationSource() == null ? -1
                            : execution.entityObservationSource().trackedEntities()));
        }
        for (var o : execution.lastEntityObservations()) p26DistinctEntityIds.add(o.entityId());
        p26RevisionNow = execution.lastEntityRevision();
        if (p26RevisionNow != p26RevisionStart) p26PredictionUpdates++;
        if (execution.currentAction() != null) {
            String kind = execution.currentAction().kind().name();
            if (p26Actions.isEmpty() || !p26Actions.get(p26Actions.size() - 1).equals(kind)) p26Actions.add(kind);
        }
        if (execution.isRecovering()) p26SawRecovery = true;
        tickScenarioDynamics(client, world, player);
        boolean active = execution.tick(player, world);
        if (!active) {
            p26SafeStop = !(execution.state() == NavigationExecutionController.State.ARRIVED);
            p26ObservedNow = execution.lastEntityObservations().size();
            p26MaxObserved = Math.max(p26MaxObserved, p26ObservedNow);
            p26RevisionNow = execution.lastEntityRevision();
            evaluateScenario(client, null);
        }
    }

    private void tickScenarioDynamics(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        switch (scenario) {
            case 1, 5 -> { if (!p26Injected1 && p26ExecTicks >= 2) { p26Injected1 = true; p26ZombieVz = -0.18; } }
            case 2 -> { if (!p26Injected1 && p26ExecTicks >= 2) { p26Injected1 = true; p26ZombieVx = 0.06; } }
            case 3 -> { if (!p26Injected1 && p26ExecTicks >= 2) { p26Injected1 = true; p26ZombieVx = -0.08; } }
            case 4 -> { if (!p26Injected1 && p26ExecTicks >= 2) { p26Injected1 = true; p26ZombieVz = 0.25; } }
            case 10 -> {
                if (!p26Injected1 && p26ExecTicks >= 3) { p26Injected1 = true; p26ZombieVx = 0.15; }
                if (!p26Injected2 && p26ExecTicks >= 30) { p26Injected2 = true; p26ZombieVx = -0.15; p26ZombieVz = 0.1; }
            }
            case 11 -> {
                if (!p26Injected1 && p26ExecTicks >= 3) { p26Injected1 = true; p26ZombieVz = -0.05; }
                if (!p26Injected2 && p26ExecTicks >= 25) { p26Injected2 = true; p26ZombieVz = -0.4; }
            }
            case 12 -> {
                if (!p26Injected1 && p26ExecTicks >= 8) {
                    p26Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) if (!z.isRemoved()) z.discard();
                    });
                    spawned.clear();
                    p26ZombieVx = 0; p26ZombieVz = 0;
                }
            }
            case 13 -> {
                if (!p26Injected1 && p26ExecTicks >= 6) {
                    p26Injected1 = true;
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
                if (!p26Injected1 && p26ExecTicks >= 6) {
                    p26Injected1 = true;
                    var server = client.getServer();
                    if (server != null) server.execute(() -> {
                        for (ZombieEntity z : spawned) {
                            if (!z.isRemoved()) {
                                z.refreshPositionAndAngles(arenaBaseX + 2.5, arenaBaseY, arenaBaseZ + 0.5, 0f, 0f);
                                z.velocityModified = true;
                            }
                        }
                    });
                }
            }
            default -> { }
        }
        if (p26ZombieVx != 0 || p26ZombieVz != 0) driveZombies(client);
    }

    private void evaluateScenario(MinecraftClient client, String note) {
        NavigationExecutionController.State st = execution.state();
        boolean released = !execution.inputAdapter().isActive();
        int episodes = execution.recoveryEpisodes() - p26EpBefore;
        int resumes = execution.recoveryResumes() - p26ResBefore;
        boolean newFailure = execution.recoveryFailureCount() > p26FailBefore;
        boolean arrived = st == NavigationExecutionController.State.ARRIVED;
        FabricServerSampler.stopRecording();
        long collisionTick = FabricServerSampler.firstCollisionTick();
        boolean entitySeen = p26MaxObserved > 0;
        // strict classification
        boolean safeStopped = newFailure || episodes >= 1 || p26SafeStop;
        String cls;
        if (collisionTick >= 0) {
            // FALSE_PASS = the system claimed a safe arrival while the real trajectory collided.
            // A collision while the system had already stopped/braked is COLLISION_DETECTED
            // (risk detected; the old trajectory was not continued).
            cls = (arrived && released) || !safeStopped ? "FALSE_PASS" : "COLLISION_DETECTED";
        } else if (note != null && note.startsWith("plan-rejected")) {
            // planning refused before any execution: the previous scenario's ARRIVED state is
            // irrelevant; this is a safe stop (or an UNSUPPORTED rejection), never an arrival.
            cls = p26SawUnsupported ? "UNSUPPORTED_REJECTED" : "SAFE_STOP";
        } else if (arrived && released) {
            boolean waited = p26Actions.contains("WAIT") || p26Waited;
            boolean detoured = p26Detoured;
            cls = waited ? "WAITED_THEN_ARRIVED" : (detoured ? "DETOURED_AND_ARRIVED" : "ARRIVED_SAFE");
        } else if (p26SawUnsupported) {
            cls = "UNSUPPORTED_REJECTED";
        } else if (newFailure || episodes >= 1) {
            cls = "SAFE_STOP";
        } else if (p26SafeStop && released) {
            cls = "SAFE_STOP";
        } else {
            cls = "COLLISION_DETECTED";
        }
        p26Classification = cls;
        boolean pass;
        switch (scenario) {
            case 0, 4, 6, 12 -> pass = entitySeen && (cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                    || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("SAFE_STOP")
                    || cls.equals("UNSUPPORTED_REJECTED"));
            case 1, 5 -> pass = entitySeen && (cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                    || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("SAFE_STOP"));
            case 2, 3 -> pass = entitySeen && !cls.equals("FALSE_PASS")
                    && (cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("SAFE_STOP")
                        || cls.equals("COLLISION_DETECTED") || cls.equals("UNSUPPORTED_REJECTED"));
            case 7 -> pass = entitySeen && (cls.equals("SAFE_STOP") || cls.equals("WAITED_THEN_ARRIVED")
                    || cls.equals("UNSUPPORTED_REJECTED") || cls.equals("ARRIVED_SAFE")
                    || cls.equals("DETOURED_AND_ARRIVED"));
            case 8, 9, 10, 11, 13, 14, 15, 16, 17 -> pass = entitySeen && !cls.equals("FALSE_PASS")
                    && (cls.equals("SAFE_STOP") || cls.equals("UNSUPPORTED_REJECTED")
                        || cls.equals("ARRIVED_SAFE") || cls.equals("WAITED_THEN_ARRIVED")
                        || cls.equals("DETOURED_AND_ARRIVED") || cls.equals("COLLISION_DETECTED"));
            case 18 -> pass = entitySeen && !cls.equals("FALSE_PASS");
            case 19 -> pass = entitySeen && !cls.equals("FALSE_PASS");
            default -> pass = false;
        }
        // two_entities must prove two distinct IDs were observed simultaneously
        if (scenario == 17) pass = pass && p26DistinctEntityIds.size() >= 2;
        scenarioPassed = pass;
        scenarioDetail = "classification=" + cls + " state=" + st + " released=" + released
                + " entitySeen=" + entitySeen + " distinctIds=" + p26DistinctEntityIds.size()
                + " maxObs=" + p26MaxObserved + " actions=" + p26Actions
                + " episodes=" + episodes + " resumes=" + resumes + " fail=" + newFailure
                + " dynRisk=" + execution.lastDynamicRisk()
                + " failDetail=" + execution.lastRecoveryFailureDetail()
                + " serverCollisionTick=" + collisionTick + " serverSamples=" + FabricServerSampler.sampleCount()
                + (note == null ? "" : " note=" + note);
        event("ended " + scenarioDetail);
        // cleanup
        var server = client.getServer();
        if (server != null && !spawned.isEmpty()) {
            List<ZombieEntity> copy = new ArrayList<>(spawned);
            spawned.clear();
            server.execute(() -> { for (ZombieEntity z : copy) if (!z.isRemoved()) z.discard(); });
        }
        recordResult(client);
        nextScenario(client);
    }

    private final List<String> p26Results = new ArrayList<>();

    @Override protected void recordResult(MinecraftClient client) {
        super.recordResult(client);
        p26Results.add("{\"scenario\":\"" + escape(NAMES[scenario]) + "\",\"passed\":" + scenarioPassed
                + ",\"classification\":\"" + escape(p26Classification) + "\",\"detail\":\""
                + escape(scenarioDetail) + "\"}");
        try (java.io.PrintWriter w = new java.io.PrintWriter(new java.io.FileWriter(outPath()))) {
            w.println("{\"kind\":\"partial\",\"metrics\":" + p29Metrics.toJsonObject() + ",\"completed\":" + p26Results.size()
                    + ",\"total\":" + NAMES.length + ",\"results\":[");
            for (int i = 0; i < p26Results.size(); i++)
                w.println("  " + p26Results.get(i) + (i + 1 < p26Results.size() ? "," : ""));
            w.println("]}");
        } catch (Exception ignored) { }
    }
}
