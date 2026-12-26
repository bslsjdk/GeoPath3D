package io.geopath3d.fabric.client;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.WaitAction;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.fabric.MinecraftMotionParameters;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PerfTrace;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.TickClock;
import io.geopath3d.runtime.TimedPath;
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

import java.io.FileWriter;
import java.io.PrintWriter;
import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-37 real-client end-to-end performance harness (-Dgeopath3d.phase37perf=1).
 *
 * Measures the full chain inside a real Minecraft 1.21.1 Fabric client at Render Distance 4:
 * idle before mod work, idle with mod loaded, static navigation, long navigation, continuous
 * navigation, WAIT execution, dynamic entities, multi-entity, crossing entity, dynamic recovery
 * and long idle / task switching. Per-stage wall/CPU/allocation samples go through
 * {@link PerfTrace} (fixed primitive ring buffers, raw samples preserved to a separate file).
 * Main-thread client tick interval is sampled independently of the planner worker.
 */
public final class ClientPhase37PerfHarness {
    public static boolean enabled() { return System.getProperty("geopath3d.phase37perf") != null; }

    private static final String[] NAMES = {
            "off_idle", "on_idle", "static_nav", "static_long", "continuous_nav",
            "wait_zero_control", "dynamic_entities", "multi_entity", "crossing_entity",
            "dynamic_recovery", "long_idle_task_switch"
    };

    private final ThreadMXBean tmx = ManagementFactory.getThreadMXBean();
    private final List<GarbageCollectorMXBean> gcBeans = ManagementFactory.getGarbageCollectorMXBeans();
    private final List<String> scenarioJson = new ArrayList<>();
    private final Map<String, String> rawByScenario = new LinkedHashMap<>();
    private final List<ZombieEntity> zombies = new ArrayList<>();
    private final Map<ZombieEntity, double[]> zOrigin = new java.util.concurrent.ConcurrentHashMap<>();
    private final Map<ZombieEntity, Long> zT0 = new java.util.concurrent.ConcurrentHashMap<>();
    private final Map<ZombieEntity, double[]> zVel = new java.util.concurrent.ConcurrentHashMap<>();

    private int scenario, phase, ticks, scenarioTicks, rep, reps;
    private boolean finished;
    private int arenaX, arenaY, arenaZ;
    private boolean arenaBuilt;
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricNavigationExecution execution;
    private FabricEntityObservationSource obs;
    private FabricWorldSnapshotService collection;
    private PlayerState startPlayer;
    private Vector3 goal;
    private int quietTicks;
    private long quietVersion = -1;
    private int observeTicks;
    private long lastTickNanos;
    private long lastCpuNanos;
    private long lastAllocBytes;
    private long scenarioStartTick;
    private long scenarioPlanStartNanos;
    private final List<Long> planWallNanos = new ArrayList<>();
    private final List<Long> planWorkerNanos = new ArrayList<>();
    private final List<Long> acceptNanos = new ArrayList<>();
    private final List<Long> execTickNanos = new ArrayList<>();
    private final List<Long> recoveryFirstTickNanos = new ArrayList<>();
    private int execTicks, recoveryTicks, executions;
    private boolean injected;
    private long heapPeak;
    private long gcCountStart, gcTimeStart;
    private int passedReps, totalReps;
    private String lastError = "";
    private int idleLeft;
    private int switchCycles;
    private final StringBuilder rawAll = new StringBuilder("{\n");
    private boolean rawFirst = true;
    private String outPath;

    public void tick(MinecraftClient client) {
        if (!enabled() || finished) return;
        long now = System.nanoTime();
        long cpu = tmx.isThreadCpuTimeSupported() ? tmx.getCurrentThreadCpuTime() : 0;
        long alloc = -1;
        try {
            if (tmx instanceof com.sun.management.ThreadMXBean t) alloc = t.getCurrentThreadAllocatedBytes();
        } catch (RuntimeException ignored) { }
        if (lastTickNanos != 0) {
            PerfTrace.recordNanos("client_tick", now - lastTickNanos,
                    cpu > 0 && lastCpuNanos > 0 ? cpu - lastCpuNanos : 0,
                    alloc >= 0 && lastAllocBytes >= 0 ? alloc - lastAllocBytes : 0);
        }
        lastTickNanos = now; lastCpuNanos = cpu; lastAllocBytes = alloc;
        ticks++;
        if (ticks > 40000) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) return;
        if (ticks % 400 == 0) {
            System.out.println("[GeoPath3D][phase37perf] ticks=" + ticks + " scenario="
                    + (scenario < NAMES.length ? NAMES[scenario] : "done") + " phase=" + phase);
        }
        long used = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        heapPeak = Math.max(heapPeak, used);
        if (scenario >= NAMES.length) { finish(client, "done"); return; }
        try {
            if (scenario == 0 || scenario == 1 || scenario == 10) tickIdle(client);
            else tickNav(client);
        } catch (Throwable t) {
            lastError = String.valueOf(t);
            finish(client, "error");
        }
    }

    private void beginScenario(MinecraftClient client) {
        PerfTrace.reset();
        PerfTrace.setEnabled(true);
        scenarioStartTick = ticks;
        planWallNanos.clear(); planWorkerNanos.clear(); acceptNanos.clear(); execTickNanos.clear();
        recoveryFirstTickNanos.clear();
        passedReps = 0; totalReps = 0; lastError = ""; execTicks = 0; recoveryTicks = 0;
        executions = 0; injected = false; heapPeak = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        gcCountStart = gcCount(); gcTimeStart = gcTime();
        phase = 0; rep = 0; quietTicks = 0; quietVersion = -1; observeTicks = 0;
        if (service == null) {
            source = new FabricWorldStateSource(client.world);
            service = new FabricNavigationService();
            execution = new FabricNavigationExecution();
            obs = new FabricEntityObservationSource(3, 900, 0.02);
            execution.setRecoveryService(service);
            execution.setEntityObservationSource(obs);
            service.setEntityObservationSource(obs);
        }
        if (service != null) service.setDynamicMaxExpansions(scenario == 3 ? 30000 : 12000);
        if (scenario == 1 || scenario == 2 || scenario == 3 || scenario == 4 || scenario == 5
                || scenario == 6 || scenario == 7 || scenario == 8 || scenario == 9 || scenario == 10) {
            // execution is created so "mod loaded, not navigating" includes allocation but no tick work
        }
        String name = NAMES[scenario];
        System.out.println("[GeoPath3D][phase37perf] scenario " + name + " start");
        if (scenario == 0 || scenario == 1) {
            reps = 1; totalReps = 1; phase = 9; idleLeft = 120;
            return;
        }
        reps = switch (scenario) {
            case 2 -> 3;
            case 3 -> 2;
            case 4 -> 5;
            case 5 -> 2;
            case 6 -> 2;
            case 7 -> 2;
            case 8 -> 1;
            case 9 -> 2;
            case 10 -> 2;
            default -> 1;
        };
        totalReps = reps;
        if (scenario == 10) { idleLeft = 200; switchCycles = 0; phase = 10; return; }
        ensureArena(client);
        resetArena(client);
    }

    private long gcCount() {
        long n = 0; for (var b : gcBeans) n += Math.max(0, b.getCollectionCount()); return n;
    }
    private long gcTime() {
        long n = 0; for (var b : gcBeans) n += Math.max(0, b.getCollectionTime()); return n;
    }

    private void ensureArena(MinecraftClient client) {
        if (arenaBuilt || client.player == null) return;
        arenaX = (int) Math.floor(client.player.getX());
        arenaY = (int) Math.floor(client.player.getY());
        arenaZ = (int) Math.floor(client.player.getZ());
        arenaBuilt = true;
        if (client.getServer() != null) {
            var server = client.getServer();
            server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
            final int ax = arenaX, ay = arenaY, az = arenaZ;
            server.execute(() -> {
                ServerWorld sw = server.getOverworld();
                if (sw == null) return;
                var stone = Blocks.STONE.getDefaultState();
                var air = Blocks.AIR.getDefaultState();
                for (int dx = -10; dx <= 16; dx++)
                    for (int dz = -10; dz <= 10; dz++) {
                        for (int dy = 0; dy <= 6; dy++)
                            sw.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), air);
                        for (int dy = -1; dy >= -4; dy--)
                            sw.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), stone);
                    }
                sw.getGameRules().get(net.minecraft.world.GameRules.DO_MOB_SPAWNING).set(false, server);
                sw.getGameRules().get(net.minecraft.world.GameRules.RANDOM_TICK_SPEED).set(0, server);
                sw.getGameRules().get(net.minecraft.world.GameRules.DO_FIRE_TICK).set(false, server);
                sw.getGameRules().get(net.minecraft.world.GameRules.DO_WEATHER_CYCLE).set(false, server);
                sw.getGameRules().get(net.minecraft.world.GameRules.DO_DAYLIGHT_CYCLE).set(false, server);
                sw.setTimeOfDay(6000);
                discardAmbientMobs(sw, ax, ay, az);
            });
        }
    }

    private static void discardAmbientMobs(ServerWorld sw, int ax, int ay, int az) {
        var box = new net.minecraft.util.math.Box(ax - 20, ay - 6, az - 20, ax + 24, ay + 12, az + 20);
        for (var e : sw.getOtherEntities(null, box)) {
            if (e instanceof net.minecraft.entity.mob.MobEntity
                    || e instanceof net.minecraft.entity.passive.PassiveEntity) e.discard();
        }
    }

    private void clearZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        List<ZombieEntity> copy = new ArrayList<>(zombies);
        zombies.clear(); zOrigin.clear(); zT0.clear(); zVel.clear();
        server.execute(() -> { for (ZombieEntity z : copy) if (!z.isRemoved()) z.discard(); });
    }

    private void resetArena(MinecraftClient client) {
        clearZombies(client);
        obs.clearMotionHistory();
        if (execution != null) execution.release();
        if (client.getServer() != null && client.player != null) {
            var server = client.getServer();
            final int ax = arenaX, ay = arenaY, az = arenaZ;
            final java.util.UUID uuid = client.player.getUuid();
            server.execute(() -> {
                ServerWorld sw = server.getOverworld();
                if (sw == null) return;
                var stone = Blocks.STONE.getDefaultState();
                var air = Blocks.AIR.getDefaultState();
                for (int dx = -10; dx <= 16; dx++)
                    for (int dz = -10; dz <= 10; dz++) {
                        for (int dy = 0; dy <= 6; dy++)
                            sw.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), air);
                        sw.setBlockState(new BlockPos(ax + dx, ay - 1, az + dz), stone);
                    }
                discardAmbientMobs(sw, ax, ay, az);
                var sp = server.getPlayerManager().getPlayer(uuid);
                if (sp != null) sp.teleport(sw, ax + 0.5, ay, az + 0.5, 0f, 0f);
            });
        }
        phase = 1; scenarioTicks = 0; quietTicks = 0; quietVersion = -1;
    }

    private void tickIdle(MinecraftClient client) {
        if (phase == 0) { beginScenario(client); return; }
        if (phase == 9) {
            idleLeft--;
            if (idleLeft <= 0) finishScenario(client, true);
            return;
        }
        if (phase == 10) { // long idle then task switch
            if (idleLeft > 0) { idleLeft--; return; }
            switchCycles++;
            if (switchCycles > reps) { finishScenario(client, passedReps >= reps); return; }
            ensureArena(client);
            resetArena(client);
            return;
        }
        tickNav(client);
    }

    private void tickNav(MinecraftClient client) {
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        if (phase == 0) { beginScenario(client); return; }
        if (phase == 10) { tickIdle(client); return; }
        switch (phase) {
            case 1 -> { // settle after teleport / arena change
                scenarioTicks++;
                if (scenarioTicks < 30) return;
                boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
                boolean atCenter = Math.hypot(player.getX() - (arenaX + 0.5), player.getZ() - (arenaZ + 0.5)) < 0.6;
                long v = source.environmentVersion();
                if (v != quietVersion) { quietVersion = v; quietTicks = 0; return; }
                quietTicks++;
                if (!stationary || !atCenter || quietTicks < 25) return;
                startPlayer = FabricPlayerStateAdapter.capture(player);
                int maxDx = (scenario == 3) ? 16 : 8;
                collection = service.startCollection(source, arenaX - 8, arenaY - 3, arenaZ - 8,
                        arenaX + maxDx, arenaY + 4, arenaZ + 8, 0.5, 1024, player);
                phase = 2;
            }
            case 2 -> { // collect slices; spawn entities after snapshot complete
                if (!collection.collectSlice(1024)) return;
                if (scenario == 6 || scenario == 7 || scenario == 8) {
                    spawnZombies(client);
                    observeTicks = 0;
                }
                phase = 3;
            }
            case 3 -> { // observation warmup for dynamic scenarios
                if (scenario == 6 || scenario == 7 || scenario == 8) {
                    driveZombies(client);
                    var roi = io.geopath3d.geometry.AABB.of(arenaX - 8, arenaY - 4, arenaZ - 8,
                            arenaX + 12, arenaY + 8, arenaZ + 8);
                    obs.observeResult(world, TickClock.current(), roi);
                    observeTicks++;
                    if (observeTicks < 6) return;
                }
                submitPlan(client);
            }
            case 4 -> { // waiting for plan result (client tick interval still sampled)
            }
            case 5 -> { // executing
                execTicks++;
                if (scenario == 6 || scenario == 7 || scenario == 8) driveZombies(client);
                if (execTicks > 2400) { failRep("exec-timeout"); return; }
                if (scenario == 9 && execTicks >= 5 && !injected) {
                    injected = true;
                    if (client.getServer() != null) {
                        var server = client.getServer();
                        final int bx = arenaX + 2, by = arenaY, bz = arenaZ;
                        server.execute(() -> {
                            ServerWorld sw = server.getOverworld();
                            if (sw == null) return;
                            var stone = Blocks.STONE.getDefaultState();
                            sw.setBlockState(new BlockPos(bx, by, bz), stone);
                            sw.setBlockState(new BlockPos(bx, by + 1, bz), stone);
                        });
                    }
                }
                long t0 = System.nanoTime();
                boolean active = execution.tick(player, world);
                execTickNanos.add(System.nanoTime() - t0);
                if (execution.isRecovering()) {
                    recoveryTicks++;
                    long first = execution.firstRecoveryTickMsValue();
                    if (first >= 0 && recoveryFirstTickNanos.isEmpty()) recoveryFirstTickNanos.add(first * 1_000_000L);
                }
                if (!active) {
                    NavigationExecutionController.State st = execution.state();
                    boolean ok = st == NavigationExecutionController.State.ARRIVED;
                    if (scenario == 9) ok = st == NavigationExecutionController.State.ARRIVED && execution.recoveryEpisodes() > 0;
                    if (scenario == 8) ok = st == NavigationExecutionController.State.ARRIVED
                            || st == NavigationExecutionController.State.STOPPED
                            || st == NavigationExecutionController.State.STALE;
                    if (ok) passedReps++;
                    else lastError = "ended " + st + ": " + execution.status();
                    rep++;
                    if (rep >= reps) finishScenario(client, passedReps >= reps);
                    else resetArena(client);
                }
            }
            case 6 -> {
                if (rep >= reps) finishScenario(client, passedReps >= reps);
                else resetArena(client);
            }
            default -> { }
        }
    }

    private void submitPlan(MinecraftClient client) {
        startPlayer = FabricPlayerStateAdapter.capture(client.player);
        if (scenario == 5) {
            submitWaitPlan(client);
            return;
        }
        goal = new Vector3(arenaX + (scenario == 3 ? 10.5 : 4.5), arenaY, arenaZ + 0.5);
        long nowTick = TickClock.current();
        long t0 = System.nanoTime();
        scenarioPlanStartNanos = t0;
        final long epoch = FabricNavigationExecution.sessionEpoch();
        final boolean longStatic = scenario == 3;
        var future = longStatic
                ? service.submit(collection, startPlayer, goal, 0.5,
                        SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                : service.submitDynamic(collection, startPlayer, goal, 0.5,
                        SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000),
                        client.world, nowTick);
        future.thenAccept(res -> client.execute(() -> {
                    long wall = System.nanoTime() - scenarioPlanStartNanos;
                    if (finished || client.world == null || client.player == null) return;
                    if (phase != 4) return;
                    planWallNanos.add(wall);
                    planWorkerNanos.add(res.elapsedNanos());
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    long a0 = System.nanoTime();
                    var accepted = longStatic
                            ? service.acceptResult(res, client.world, now, live,
                                String.valueOf(client.world.getRegistryKey()))
                            : service.acceptResult(res, client.world, now, live,
                                String.valueOf(client.world.getRegistryKey()), DynamicRevision.current());
                    acceptNanos.add(System.nanoTime() - a0);
                    if (!accepted.usable()) {
                        boolean transientRace = planWallNanos.size() <= 4 && accepted.note() != null
                                && (accepted.note().contains("live region version")
                                || accepted.note().contains("newer request")
                                || accepted.note().contains("GOAL_BLOCKED"));
                        if (transientRace) { resetArena(client); return; }
                        failRep("not-usable:" + accepted.status() + ":" + accepted.note());
                        return;
                    }
                    boolean started = longStatic
                            ? execution.start(client.player, accepted.path(), accepted.requestId(),
                                source, live, collection.coverage(), collection.contentRevision())
                            : execution.start(client.player, accepted.path(), accepted.requestId(),
                                source, live, collection.coverage(), collection.contentRevision(),
                                accepted.timedPath(), accepted.dynamicRevision());
                    if (!started) { failRep("start-rejected:" + execution.status()); return; }
                    executions++;
                    execTicks = 0; injected = false; phase = 5;
                }));
        phase = 4;
    }

    private void submitWaitPlan(MinecraftClient client) {
        try {
            var snapshot = collection.buildResult().snapshot();
            var profile = MinecraftPlayerProfiles.fromState(startPlayer,
                    MinecraftMotionParameters.fromPlayer(client.player, client.world));
            var cw = new CollisionWorld(snapshot);
            ActionGenerator gen = new ActionGenerator(profile, cw);
            Vector3 p0 = new Vector3(startPlayer.x(), startPlayer.y(), startPlayer.z());
            Vector3 p1 = new Vector3(arenaX + 3.5, arenaY, arenaZ + 0.5);
            Action w1 = gen.generate(p0, p1, false).action();
            Vector3 p1a = w1 == null ? p1 : w1.end();
            Action wait = WaitAction.build(profile, cw, p1a, 20);
            Action w2 = wait == null ? null : gen.generate(p1a, new Vector3(arenaX + 4.5, arenaY, arenaZ + 0.5), false).action();
            if (w1 == null || wait == null || w2 == null) { failRep("wait-plan-null"); return; }
            Path path = Path.ofWithSegments(List.of(p0, p1a, p1a, new Vector3(arenaX + 4.5, arenaY, arenaZ + 0.5)),
                    List.of(PathSegment.ofAction(w1), PathSegment.ofAction(wait), PathSegment.ofAction(w2)),
                    profile, collection.contentRevision())
                    .withValidationStatus(Path.ValidationStatus.VALID, List.of());
            long now = TickClock.current();
            TimedPath tp = TimedPath.of(path, now, now + w1.ticks() + wait.ticks() + w2.ticks(), DynamicRevision.current());
            RegionVersion live = service.currentRegionVersion(collection);
            long t0 = System.nanoTime();
            scenarioPlanStartNanos = t0;
            boolean started = execution.start(client.player, path, 37005L, source, live,
                    collection.coverage(), collection.contentRevision(), tp, DynamicRevision.current());
            planWallNanos.add(System.nanoTime() - t0);
            planWorkerNanos.add(0L);
            acceptNanos.add(0L);
            if (!started) { failRep("wait-start-rejected:" + execution.status()); return; }
            executions++;
            execTicks = 0; injected = false; phase = 5;
        } catch (RuntimeException e) {
            failRep("wait-plan-error:" + e);
        }
    }

    private void failRep(String why) {
        lastError = why;
        rep++;
        phase = 6;
    }

    private void spawnZombies(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        final int ax = arenaX, ay = arenaY, az = arenaZ;
        final int count = scenario == 6 ? 4 : scenario == 7 ? 8 : 1;
        final boolean crossing = scenario == 8;
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            for (int i = 0; i < count; i++) {
                ZombieEntity z = EntityType.ZOMBIE.create(sw);
                if (z == null) continue;
                double x, zz, vx = 0, vz = 0;
                if (crossing) {
                    x = ax + 3.0; zz = az - 3.0; vz = 0.12;
                } else {
                    int ring = i % 4;
                    int layer = i / 4;
                    x = ax + 2.0 + ring * 2.0;
                    zz = az + (ring % 2 == 0 ? 4.0 + layer * 2.0 : -4.0 - layer * 2.0);
                }
                z.refreshPositionAndAngles(x, ay, zz, 0f, 0f);
                z.setPersistent(); z.setAiDisabled(true); z.setNoGravity(true);
                sw.spawnEntity(z);
                z.setVelocity(new Vec3d(vx, 0, vz));
                zombies.add(z);
                zOrigin.put(z, new double[]{x, zz, ay});
                zT0.put(z, sw.getTime());
                zVel.put(z, new double[]{vx, vz});
            }
        });
    }

    private void driveZombies(MinecraftClient client) {
        if (client.getServer() == null || zombies.isEmpty()) return;
        var server = client.getServer();
        server.execute(() -> {
            for (ZombieEntity z : zombies) {
                if (z.isRemoved() || !z.isAlive()) continue;
                double[] vel = zVel.get(z);
                double[] origin = zOrigin.get(z);
                Long t0 = zT0.get(z);
                if (vel == null || origin == null || t0 == null) continue;
                if (vel[0] == 0 && vel[1] == 0) { z.setVelocity(Vec3d.ZERO); continue; }
                long now = z.getWorld().getTime();
                double dt = now - t0;
                z.refreshPositionAndAngles(origin[0] + vel[0] * dt, origin[2], origin[1] + vel[1] * dt, z.getYaw(), 0f);
                z.setVelocity(new Vec3d(vel[0], 0, vel[1]));
                z.velocityModified = true;
            }
        });
    }

    private void finishScenario(MinecraftClient client, boolean passed) {
        finishScenario(client, passed, null);
    }

    private void finishScenario(MinecraftClient client, boolean passed, String note) {
        String name = NAMES[scenario];
        String summary = PerfTrace.summaryJson();
        String raw = PerfTrace.rawJson();
        rawByScenario.put(name, raw);
        long gcN = gcCount() - gcCountStart;
        long gcMs = gcTime() - gcTimeStart;
        long planWallP50 = pct(planWallNanos, 0.5), planWallP95 = pct(planWallNanos, 0.95);
        long planWorkerP50 = pct(planWorkerNanos, 0.5), planWorkerP95 = pct(planWorkerNanos, 0.95);
        long acceptP50 = pct(acceptNanos, 0.5);
        long execP50 = pct(execTickNanos, 0.5), execP95 = pct(execTickNanos, 0.95), execP99 = pct(execTickNanos, 0.99);
        long recFirst = recoveryFirstTickNanos.isEmpty() ? -1 : recoveryFirstTickNanos.get(0);
        StringBuilder sb = new StringBuilder();
        sb.append("    {\"name\":\"").append(name).append("\",\"passed\":").append(passed)
          .append(",\"reps\":").append(reps).append(",\"passedReps\":").append(passedReps)
          .append(",\"ticks\":").append(ticks - scenarioStartTick)
          .append(",\"execTicks\":").append(execTicks)
          .append(",\"recoveryTicks\":").append(recoveryTicks)
          .append(",\"planWallP50us\":").append(planWallP50 / 1000.0)
          .append(",\"planWallP95us\":").append(planWallP95 / 1000.0)
          .append(",\"planWorkerP50us\":").append(planWorkerP50 / 1000.0)
          .append(",\"planWorkerP95us\":").append(planWorkerP95 / 1000.0)
          .append(",\"acceptP50us\":").append(acceptP50 / 1000.0)
          .append(",\"execTickP50us\":").append(execP50 / 1000.0)
          .append(",\"execTickP95us\":").append(execP95 / 1000.0)
          .append(",\"execTickP99us\":").append(execP99 / 1000.0)
          .append(",\"recoveryFirstTickUs\":").append(recFirst < 0 ? -1 : recFirst / 1000.0)
          .append(",\"gcCount\":").append(gcN).append(",\"gcMs\":").append(gcMs)
          .append(",\"heapPeakMB\":").append(heapPeak / (1024 * 1024))
          .append(",\"error\":\"").append(esc(lastError)).append("\"")
          .append(",\"stages\":").append(summary)
          .append("}");
        scenarioJson.add(sb.toString());
        PerfTrace.setEnabled(false);
        scenario++;
        if (scenario >= NAMES.length) { finish(client, "done"); return; }
        beginScenario(client);
    }

    private static long pct(List<Long> list, double p) {
        if (list.isEmpty()) return 0;
        List<Long> copy = new ArrayList<>(list);
        java.util.Collections.sort(copy);
        int idx = Math.min(copy.size() - 1, (int) Math.ceil(p * copy.size()) - 1);
        return copy.get(Math.max(0, idx));
    }

    private static String esc(String s) {
        return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ");
    }

    private void finish(MinecraftClient client, String kind) {
        if (finished) return;
        finished = true;
        if (execution != null) execution.release();
        if (obs != null) PerfTrace.setEnabled(false);
        outPath = System.getProperty("geopath3d.phase37perf.out", "phase37perf.json");
        try (PrintWriter w = new PrintWriter(new FileWriter(outPath))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"status\": \"" + esc(lastError) + "\",");
            w.println("  \"renderDistance\": " + (client.options == null ? -1 : client.options.getViewDistance().getValue()) + ",");
            w.println("  \"cpuCount\": " + Runtime.getRuntime().availableProcessors() + ",");
            w.println("  \"maxHeapMB\": " + (Runtime.getRuntime().maxMemory() / (1024 * 1024)) + ",");
            w.println("  \"usedHeapMB\": " + ((Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory()) / (1024 * 1024)) + ",");
            w.println("  \"heapPeakMB\": " + (heapPeak / (1024 * 1024)) + ",");
            w.println("  \"gcCount\": " + gcCount() + ",");
            w.println("  \"gcMs\": " + gcTime() + ",");
            w.println("  \"threadCount\": " + Thread.activeCount() + ",");
            w.println("  \"scenarios\": [");
            for (int i = 0; i < scenarioJson.size(); i++)
                w.println(scenarioJson.get(i) + (i + 1 < scenarioJson.size() ? "," : ""));
            w.println("  ]");
            w.println("}");
        } catch (Exception e) {
            try { java.nio.file.Files.writeString(java.nio.file.Path.of(outPath + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
        try (PrintWriter w = new PrintWriter(new FileWriter(outPath + ".raw.json"))) {
            w.println("{");
            boolean first = true;
            for (var e : rawByScenario.entrySet()) {
                if (!first) w.println(",");
                first = false;
                w.println("  \"" + e.getKey() + "\": " + e.getValue());
            }
            w.println("}");
        } catch (Exception ignored) { }
        client.scheduleStop();
    }
}
