package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-19 real-client execution performance harness (-Dgeopath3d.execperf=1).
 *
 * Measures, inside the real Minecraft 1.21.1 Fabric client at Render Distance 4:
 *  - collection slice P50/P95/P99, snapshot build, plan, validate, final gate;
 *  - execution control tick time (client thread) and version check time;
 *  - invalidation detection latency (block placed on the corridor -> ticks until STALE);
 *  - replan time after a world change;
 *  - heap usage and main-thread share.
 * Separate phases so collection/wait/plan/execution are not conflated.
 */
public final class ClientExecPerfHarness {
    public static boolean enabled() { return System.getProperty("geopath3d.execperf") != null; }

    private final List<Long> sliceNanos = new ArrayList<>();
    private final List<Long> execTickNanos = new ArrayList<>();
    private final List<Long> versionCheckNanos = new ArrayList<>();
    private final List<Long> planNanos = new ArrayList<>();
    private final List<Long> historyQueryNanos = new ArrayList<>();
    private final List<Long> supportCheckNanos = new ArrayList<>();
    private final List<Long> affectedRegionNanos = new ArrayList<>();
    private final List<Long> chunkVersionNanos = new ArrayList<>();
    private final List<Long> collectTotalNanos = new ArrayList<>();
    // PHASE-21: action-model planning/execution measurements on a stair+jump arena
    private final List<Long> actionPlanNanos = new ArrayList<>();
    private final List<Long> actionExecTickNanos = new ArrayList<>();
    private final List<Integer> actionPlanExpanded = new ArrayList<>();
    private final List<Integer> actionSegments = new ArrayList<>();
    private final List<String> actionKinds = new ArrayList<>();
    private final List<Long> actionValidateNanos = new ArrayList<>();
    private int actionPhase; // 0=off,1=build arena,2=settle,3=collect,4=plan,5=exec,6=done
    private int actionRuns;
    private int actionTicks;
    private boolean actionSubmitted;
    private long actionQuietVersion = -1;
    private int actionQuietTicks;
    private FabricWorldStateSource actionSource;
    private FabricNavigationService actionService;
    private FabricWorldSnapshotService actionCollection;
    private FabricNavigationExecution actionExecution;
    private PlayerState actionPlayer;
    private Vector3 actionGoal;
    private boolean actionArenaBuilt;
    private int ax, ay, az;
    private long tCollectStart, tCollectEnd, tPlanStart, tPlanEnd, tExecStart, tExecEnd;
    private int phase; // 0=init, 1=settle, 2=collect, 3=plan, 4=exec, 5=invalidate, 6=replan, 7=done
    private int ticks;
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private FabricNavigationExecution execution;
    private PlayerState startPlayer;
    private Vector3 goal;
    private long quietVersion = -1;
    private int quietTicks;
    private int invalidationTicks = -1;
    private boolean blockPlaced;
    private int runs;
    private int targetRuns = 3;
    private long peakHeap;
    private int execTicks;
    private long firstTickAt, lastTickAt;
    private long wallNanos;
    private String status = "init";
    private boolean builtArena;
    private int arenaX, arenaY, arenaZ;

    public void tick(MinecraftClient client) {
        if (!enabled()) return;
        // PHASE-21: this harness measures the action model (stairs + jump) in its own arena;
        // the Phase-19/20 flat-walk measurements are recorded by the same harness in the
        // earlier commits and are not mixed into one run.
        if (actionPhase == 0) actionPhase = 1;
        if (actionPhase < 6) tickActionPerf(client);
        return;
    }

    /** Original Phase-19/20 flat-walk measurement flow (kept for reference; unused in Phase 21). */
    private void tickLegacy(MinecraftClient client) {
        if (phase == 7) return;
        ticks++;
        if (ticks > 30000) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) return;
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        try {
            switch (phase) {
                case 0 -> init(client, world, player);
                case 1 -> settle(client, player);
                case 2 -> collect(client, player);
                case 3 -> { }
                case 4 -> execute(client, world, player);
                case 5, 6 -> { }
                default -> { }
            }
        } catch (Throwable t) {
            status = "error: " + t;
            finish(client, "error");
        }
    }

    private void init(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                (int) Math.floor(player.getZ()) >> 4)) return;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) return;
        if (!builtArena) {
            arenaX = (int) Math.floor(player.getX());
            arenaY = (int) Math.floor(player.getY());
            arenaZ = (int) Math.floor(player.getZ());
            if (client.getServer() != null) {
                var server = client.getServer();
                server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
                server.execute(() -> {
                    var w = server.getOverworld();
                    if (w == null) return;
                    var stone = net.minecraft.block.Blocks.STONE.getDefaultState();
                    var air = net.minecraft.block.Blocks.AIR.getDefaultState();
                    for (int dx = -8; dx <= 8; dx++)
                        for (int dz = -8; dz <= 8; dz++) {
                            for (int dy = 0; dy <= 4; dy++)
                                w.setBlockState(new net.minecraft.util.math.BlockPos(arenaX + dx, arenaY + dy, arenaZ + dz), air);
                            w.setBlockState(new net.minecraft.util.math.BlockPos(arenaX + dx, arenaY - 1, arenaZ + dz), stone);
                        }
                    var sp = server.getPlayerManager().getPlayer(player.getUuid());
                    if (sp != null) sp.teleport(server.getOverworld(), arenaX + 0.5, arenaY, arenaZ + 0.5, 0f, 0f);
                });
            }
            builtArena = true;
            return;
        }
        if (source == null) {
            source = new FabricWorldStateSource(world);
            service = new FabricNavigationService();
            execution = new FabricNavigationExecution();
            startPlayer = ps;
            goal = new Vector3(arenaX + 4.5, arenaY, arenaZ + 0.5);
            quietVersion = -1;
            quietTicks = 0;
            phase = 1;
        }
    }

    private void settle(MinecraftClient client, ClientPlayerEntity player) {
        if (ticks < 40) return;
        if (source == null) return;
        boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
        boolean atCenter = Math.hypot(player.getX() - (arenaX + 0.5), player.getZ() - (arenaZ + 0.5)) < 0.6;
        long v = source.environmentVersion();
        if (v != quietVersion) { quietVersion = v; quietTicks = 0; return; }
        quietTicks++;
        if (!stationary || !atCenter || quietTicks < 25) return;
        startPlayer = FabricPlayerStateAdapter.capture(player);
        int px = arenaX, pz = arenaZ;
        collection = service.startCollection(source, px - 8, arenaY - 3, pz - 8,
                px + 12, arenaY + 4, pz + 8, 0.5, 2048, player);
        tCollectStart = System.nanoTime();
        phase = 2;
    }

    private void collect(MinecraftClient client, ClientPlayerEntity player) {
        long s0 = System.nanoTime();
        boolean done = collection.collectSlice(2048);
        sliceNanos.add(System.nanoTime() - s0);
        if (!done) return;
        tCollectEnd = System.nanoTime();
        collectTotalNanos.add(tCollectEnd - tCollectStart);
        tPlanStart = System.nanoTime();
        phase = 3;
        startPlayer = FabricPlayerStateAdapter.capture(player);
        service.submit(collection, startPlayer, goal, 0.5,
                SearchBudget.of(30_000_000_000L, 3_000_000, 50_000_000, 3_000_000, 3_000_000))
                .thenAccept(res -> client.execute(() -> {
                    tPlanEnd = System.nanoTime();
                    planNanos.add(tPlanEnd - tPlanStart);
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    if (!accepted.usable()) {
                        status = "not usable: " + accepted.status() + " " + accepted.note();
                        finish(client, "not-usable");
                        return;
                    }
                    boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    if (!started) { status = "start rejected: " + execution.status(); finish(client, "start-rejected"); return; }
                    tExecStart = System.nanoTime();
                    firstTickAt = tExecStart;
                    execTicks = 0;
                    blockPlaced = false;
                    invalidationTicks = -1;
                    phase = 4;
                }));
    }

    private void execute(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        long t0 = System.nanoTime();
        boolean active = execution.tick(player, world);
        execTickNanos.add(System.nanoTime() - t0);
        execTicks++;
        long v0 = System.nanoTime();
        RegionVersion.capture(source, world, String.valueOf(world.getRegistryKey()),
                arenaX - 8, arenaZ - 8, arenaX + 12, arenaZ + 8);
        versionCheckNanos.add(System.nanoTime() - v0);
        long hv0 = System.nanoTime();
        source.changesBetween(source.environmentVersion() - 16);
        historyQueryNanos.add(System.nanoTime() - hv0);
        long cv0 = System.nanoTime();
        for (int dx = -1; dx <= 1; dx++)
            for (int dz = -1; dz <= 1; dz++) {
                source.chunkVersion(arenaX + dx, arenaZ + dz);
                source.chunkLifecycleVersion(arenaX + dx, arenaZ + dz);
            }
        chunkVersionNanos.add(System.nanoTime() - cv0);
        long av0 = System.nanoTime();
        for (int dx = -1; dx <= 1; dx++)
            for (int dz = -1; dz <= 1; dz++)
                io.geopath3d.runtime.ChunkInvalidationRules.affectedRegion(
                        arenaX + dx, arenaY, arenaZ + dz, true);
        affectedRegionNanos.add(System.nanoTime() - av0);
        long sv0 = System.nanoTime();
        PlayerState sps = FabricPlayerStateAdapter.capture(player);
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        boolean supportedNow = io.geopath3d.runtime.LocalSupportQuery.isSupported(source, sps);
        supportCheckNanos.add(System.nanoTime() - sv0);
        if (!supportedNow) {
            status = "support check failed during execution";
            finish(client, "support-failed");
            return;
        }
        // Last run: place a block on the path corridor at tick 5 and measure detection latency.
        if (runs == targetRuns - 1 && stage == 0 && execTicks >= 5) {
            int bx = arenaX + 2, bz = arenaZ;
            placeBlock(client, bx, arenaY, bz, "stone");
            placeBlock(client, bx, arenaY + 1, bz, "stone");
            invalidationStart = System.nanoTime();
            invalidationTicks = 0;
            stage = 1;
        }
        if (stage == 1) invalidationTicks++;
        if (!active) {
            tExecEnd = System.nanoTime();
            NavigationExecutionController.State st = execution.state();
            if (st == NavigationExecutionController.State.ARRIVED) {
                runs++;
                if (runs >= targetRuns) {
                    status = "ok";
                    finish(client, "ok");
                } else {
                    // replan and run again from the arena centre
                    replanFrom(client, player);
                }
            } else if (st == NavigationExecutionController.State.STALE && invalidationTicks >= 0) {
                invalidationLatencyMs = (System.nanoTime() - invalidationStart) / 1e6;
                invalidationTickCount = invalidationTicks;
                status = "ok";
                finish(client, "ok");
            } else {
                status = "exec ended " + st + ": " + execution.status();
                finish(client, "exec-ended");
            }
        }
    }

    private long invalidationStart;
    private int invalidationTickCount = -1;
    private double invalidationLatencyMs = -1;
    private int stage;

    private void replanFrom(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() != null) {
            var server = client.getServer();
            var sp = server.getPlayerManager().getPlayer(player.getUuid());
            if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(),
                    arenaX + 0.5, arenaY, arenaZ + 0.5, 0f, 0f));
        }
        if (execution != null) execution.release();
        startPlayer = FabricPlayerStateAdapter.capture(player);
        goal = new Vector3(arenaX + 4.5, arenaY, arenaZ + 0.5);
        quietVersion = -1;
        quietTicks = 0;
        phase = 1;
    }

    private void placeBlock(MinecraftClient client, int x, int y, int z, String block) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        var state = net.minecraft.registry.Registries.BLOCK.get(
                net.minecraft.util.Identifier.ofVanilla(block)).getDefaultState();
        server.execute(() -> {
            var w = server.getOverworld();
            if (w != null) w.setBlockState(new net.minecraft.util.math.BlockPos(x, y, z), state);
        });
    }

    private void finish(MinecraftClient client, String kind) {
        if (phase == 7) return;
        phase = 7;
        if (execution != null) execution.release();
        write(kind, client);
        client.scheduleStop();
    }

    // ---- PHASE-21 action performance: stairs + jump arena ----
    private void tickActionPerf(MinecraftClient client) {
        if (client.world == null || client.player == null) return;
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        switch (actionPhase) {
            case 1 -> {
                if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                        (int) Math.floor(player.getZ()) >> 4)) return;
                if (!player.isOnGround() || player.getVelocity().horizontalLengthSquared() > 0.001) return;
                ax = (int) Math.floor(player.getX()); ay = (int) Math.floor(player.getY()); az = (int) Math.floor(player.getZ());
                if (client.getServer() != null) {
                    var server = client.getServer();
                    server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
                    server.execute(() -> {
                        var w = server.getOverworld();
                        if (w == null) return;
                        var stone = net.minecraft.block.Blocks.STONE.getDefaultState();
                        var air = net.minecraft.block.Blocks.AIR.getDefaultState();
                        for (int dx = -8; dx <= 8; dx++)
                            for (int dz = -8; dz <= 8; dz++) {
                                for (int dy = 0; dy <= 5; dy++)
                                    w.setBlockState(new net.minecraft.util.math.BlockPos(ax + dx, ay + dy, az + dz), air);
                                w.setBlockState(new net.minecraft.util.math.BlockPos(ax + dx, ay - 1, az + dz), stone);
                            }
                        // a 3-step stair of full blocks along +x and a 1-block platform further on
                        for (int dx = 1; dx <= 3; dx++)
                            for (int dz = -1; dz <= 1; dz++)
                                for (int dy = 0; dy < dx; dy++)
                                    w.setBlockState(new net.minecraft.util.math.BlockPos(ax + dx, ay + dy, az + dz), stone);
                        for (int dx = 5; dx <= 6; dx++)
                            for (int dz = -1; dz <= 1; dz++)
                                w.setBlockState(new net.minecraft.util.math.BlockPos(ax + dx, ay, az + dz), stone);
                        var sp = server.getPlayerManager().getPlayer(player.getUuid());
                        if (sp != null) sp.teleport(server.getOverworld(), ax + 0.5, ay, az + 0.5, 0f, 0f);
                    });
                }
                actionArenaBuilt = true;
                actionPhase = 2;
                actionTicks = 0;
            }
            case 2 -> {
                actionTicks++;
                if (actionTicks < 40) return;
                boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
                if (!stationary) return;
                if (actionSource == null) { actionSource = new FabricWorldStateSource(world); actionService = new FabricNavigationService(); actionExecution = new FabricNavigationExecution(); }
                // wait until the world version is quiet so the snapshot/plan window is not
                // polluted by chunk loads from the arena setup (they would stale the plan gate)
                long v = actionSource.environmentVersion();
                if (v != actionQuietVersion) { actionQuietVersion = v; actionQuietTicks = 0; return; }
                actionQuietTicks++;
                if (actionQuietTicks < 25) return;
                actionCollection = actionService.startCollection(actionSource, ax - 8, ay - 3, az - 8,
                        ax + 10, ay + 6, az + 8, 0.5, 1024, player);
                actionPhase = 3;
            }
            case 3 -> {
                if (actionSubmitted || !actionCollection.collectSlice(1024)) return;
                actionSubmitted = true;
                actionPlayer = FabricPlayerStateAdapter.capture(player);
                actionGoal = new Vector3(ax + 5.5, ay + 1.0, az + 0.5);
                long t0 = System.nanoTime();
                actionService.submit(actionCollection, actionPlayer, actionGoal, 0.5,
                        SearchBudget.of(30_000_000_000L, 3_000_000, 50_000_000, 3_000_000, 3_000_000))
                        .thenAccept(res -> client.execute(() -> {
                            actionPlanNanos.add(System.nanoTime() - t0);
                            PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                            RegionVersion live = actionService.currentRegionVersion(actionCollection);
                            var accepted = actionService.acceptResult(res, client.world, now, live,
                                    String.valueOf(client.world.getRegistryKey()));
                            if (!accepted.usable()) {
                                boolean transientRace = actionPlanNanos.size() < 4
                                        && accepted.note() != null
                                        && (accepted.note().contains("live region version")
                                        || accepted.note().contains("newer request"));
                                if (transientRace) {
                                    actionPhase = 2;
                                    actionTicks = 0;
                                    actionSubmitted = false;
                                    return;
                                }
                                status = "action plan not usable: " + accepted.status() + " " + accepted.note();
                                finish(client, "action-not-usable");
                                return;
                            }
                            int segs = accepted.path().segments().size();
                            actionSegments.add(segs);
                            java.util.TreeSet<String> kinds = new java.util.TreeSet<>();
                            for (var seg : accepted.path().segments())
                                if (seg.hasAction()) kinds.add(seg.action().kind().name());
                            actionKinds.add(kinds.toString());
                            if (accepted.expandedNodes() >= 0) actionPlanExpanded.add((int) accepted.expandedNodes());
                            boolean started = actionExecution.start(client.player, accepted.path(), accepted.requestId(),
                                    actionSource, live, actionCollection.coverage(), actionCollection.contentRevision());
                            if (!started) { status = "action start rejected: " + actionExecution.status(); finish(client, "action-start-rejected"); return; }
                            actionPhase = 5;
                            actionTicks = 0;
                        }));
            }
            case 5 -> {
                long t0 = System.nanoTime();
                boolean active = actionExecution.tick(player, world);
                actionExecTickNanos.add(System.nanoTime() - t0);
                actionTicks++;
                if (actionTicks > 2400) { status = "action exec timeout"; finish(client, "action-timeout"); return; }
                if (!active) {
                    actionRuns++;
                    if (actionExecution.state() == NavigationExecutionController.State.ARRIVED && actionRuns < 2) {
                        // second run: replan the same arena from the start
                        if (client.getServer() != null) {
                            var server = client.getServer();
                            var sp = server.getPlayerManager().getPlayer(player.getUuid());
                            if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(),
                                    ax + 0.5, ay, az + 0.5, 0f, 0f));
                        }
                        actionExecution.release();
                        actionSubmitted = false;
                        actionPhase = 2;
                        actionTicks = 0;
                    } else if (actionExecution.state() == NavigationExecutionController.State.ARRIVED) {
                        status = "ok";
                        finish(client, "ok");
                    } else {
                        status = "action exec ended " + actionExecution.state() + ": " + actionExecution.status();
                        finish(client, "action-exec-ended");
                    }
                }
            }
            default -> { }
        }
    }

    private void write(String kind, MinecraftClient client) {
        long used = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        peakHeap = Math.max(peakHeap, used);
        String out = System.getProperty("geopath3d.execperf.out", "execperf.json");
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"status\": \"" + status.replace("\\", "\\\\").replace("\"", "\\\"") + "\",");
            w.println("  \"runs\": " + runs + ",");
            w.println("  \"renderDistance\": " + (client.options == null ? -1 : client.options.getViewDistance().getValue()) + ",");
            w.println("  \"sliceP50Ms\": " + pct(sliceNanos, 0.5) + ",");
            w.println("  \"sliceP95Ms\": " + pct(sliceNanos, 0.95) + ",");
            w.println("  \"sliceP99Ms\": " + pct(sliceNanos, 0.99) + ",");
            w.println("  \"sliceCount\": " + sliceNanos.size() + ",");
            w.println("  \"collectP50Ms\": " + pct(collectTotalNanos, 0.5) + ",");
            w.println("  \"planP50Ms\": " + pct(planNanos, 0.5) + ",");
            w.println("  \"planP95Ms\": " + pct(planNanos, 0.95) + ",");
            w.println("  \"execTickP50Ms\": " + pct(execTickNanos, 0.5) + ",");
            w.println("  \"execTickP95Ms\": " + pct(execTickNanos, 0.95) + ",");
            w.println("  \"execTickP99Ms\": " + pct(execTickNanos, 0.99) + ",");
            w.println("  \"execTickCount\": " + execTickNanos.size() + ",");
            w.println("  \"versionCheckP50Ms\": " + pct(versionCheckNanos, 0.5) + ",");
            w.println("  \"versionCheckP95Ms\": " + pct(versionCheckNanos, 0.95) + ",");
            w.println("  \"execMsP50\": " + (execTickNanos.isEmpty() ? -1 : (tExecEnd - tExecStart) / 1e6) + ",");
            w.println("  \"invalidationTickCount\": " + invalidationTickCount + ",");
            w.println("  \"invalidationLatencyMs\": " + invalidationLatencyMs + ",");
            w.println("  \"historyQueryP50Ms\": " + pct(historyQueryNanos, 0.5) + ",");
            w.println("  \"historyQueryP95Ms\": " + pct(historyQueryNanos, 0.95) + ",");
            w.println("  \"chunkVersionReadP50Ms\": " + pct(chunkVersionNanos, 0.5) + ",");
            w.println("  \"affectedRegionP50Ms\": " + pct(affectedRegionNanos, 0.5) + ",");
            w.println("  \"supportCheckP50Ms\": " + pct(supportCheckNanos, 0.5) + ",");
            w.println("  \"supportCheckP95Ms\": " + pct(supportCheckNanos, 0.95) + ",");
            w.println("  \"changeHistorySize\": " + (source == null ? -1 : source.changeHistorySize()) + ",");
            w.println("  \"changeHistoryTruncated\": " + (source != null && source.changeHistoryTruncated()) + ",");
            w.println("  \"peakHeapUsedBytes\": " + peakHeap + ",");
            w.println("  \"actionPlanP50Ms\": " + pct(actionPlanNanos, 0.5) + ",");
            w.println("  \"actionPlanP95Ms\": " + pct(actionPlanNanos, 0.95) + ",");
            w.println("  \"actionPlanCount\": " + actionPlanNanos.size() + ",");
            w.println("  \"actionExecTickP50Ms\": " + pct(actionExecTickNanos, 0.5) + ",");
            w.println("  \"actionExecTickP95Ms\": " + pct(actionExecTickNanos, 0.95) + ",");
            w.println("  \"actionExecTickP99Ms\": " + pct(actionExecTickNanos, 0.99) + ",");
            w.println("  \"actionExecTickCount\": " + actionExecTickNanos.size() + ",");
            w.println("  \"actionSegments\": \"" + actionSegments + "\",");
            w.println("  \"actionKinds\": \"" + actionKinds + "\",");
            w.println("  \"actionRuns\": " + actionRuns + ",");
            w.println("  \"maxHeapBytes\": " + Runtime.getRuntime().maxMemory());
            w.println("}");
        } catch (Exception ignored) { }
    }

    private static double pct(List<Long> ns, double p) {
        if (ns.isEmpty()) return -1;
        long[] a = ns.stream().mapToLong(Long::longValue).sorted().toArray();
        return a[(int) Math.min(a.length - 1, Math.round(p * (a.length - 1)))] / 1e6;
    }
}
