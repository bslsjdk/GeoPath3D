package io.geopath3d.benchmark;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlanOutput;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Stage 8 engine-side baseline benchmark (pure Java, no Minecraft classes).
 *
 * Covers the engine phases of the mc-ai integration chain on a synthetic flat world:
 *   1. incremental snapshot collection + build (bounded slices per tick)
 *   2. static plan (GeoPath3D.planOutput, A*)
 *   3. dynamic plan (CompactTemporalActionPlanner, empty / one obstacle)
 *   4. execution controller tick with ChangeRange gates (path chunk versions + changesBetween)
 *   5. long-run stability loop: repeat 1-4 for many rounds, sample heap / GC / threads
 *
 * Usage: java ... Stage8BaselineBenchmark [outputDir]
 * Properties: -Dstage8.reps=20 -Dstage8.rounds=60 -Dstage8.slice=512
 */
public final class Stage8BaselineBenchmark {
    private static final int REPS = Integer.getInteger("stage8.reps", 20);
    private static final int ROUNDS = Integer.getInteger("stage8.rounds", 60);
    private static final int SLICE = Integer.getInteger("stage8.slice", 512);
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final String WORLD = "world-1";
    private static final String DIM = "overworld";

    private static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        final Map<Long, Long> chunkVersions = new LinkedHashMap<>();
        final List<BlockChange> changes = new ArrayList<>();
        long env = 1;

        World() {
            for (int x = -16; x <= 16; x++)
                for (int z = -16; z <= 16; z++) {
                    blocks.put(k(x, 63, z), new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                    surfaces.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                }
        }

        static long k(int x, int y, int z) {
            return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
        }

        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xffffffffL); }

        void bump(int x, int z) {
            env++;
            chunkVersions.merge(ck(x >> 4, z >> 4), 1L, Long::sum);
            changes.add(new BlockChange(x, 63, z, x, 63, z, x, 63, z, env, "block_update"));
            if (changes.size() > 4096) changes.remove(0);
        }

        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }

        @Override public Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && x >= -16 && x <= 16 && z >= -16 && z <= 16)
                return blocks.get(k(x, y, z));
            return null;
        }

        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(SurfacePropertyMap.pack(x, y, z));
            return sp != null ? sp : SurfaceProperties.defaultSurface();
        }

        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersions.getOrDefault(ck(x >> 4, z >> 4), 1L); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public Object worldIdentity() { return WORLD; }
        @Override public String worldDimension() { return DIM; }
        @Override public int minY() { return 60; }
        @Override public int maxY() { return 70; }
        @Override public boolean supportsChangeTracking() { return true; }
        @Override public List<BlockChange> changesSince(long since) {
            List<BlockChange> out = new ArrayList<>();
            for (BlockChange c : changes) if (c.version() > since) out.add(c);
            return out;
        }
    }

    private static long allocated() {
        var mx = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return mx.getThreadAllocatedBytes(Thread.currentThread().threadId());
    }

    private static long gcCount() {
        long n = 0;
        for (GarbageCollectorMXBean b : ManagementFactory.getGarbageCollectorMXBeans())
            n += Math.max(0, b.getCollectionCount());
        return n;
    }

    private static long gcTime() {
        long n = 0;
        for (GarbageCollectorMXBean b : ManagementFactory.getGarbageCollectorMXBeans())
            n += Math.max(0, b.getCollectionTime());
        return n;
    }

    private static double pct(long[] v, double q) {
        long[] s = v.clone();
        Arrays.sort(s);
        double pos = q * (s.length - 1);
        int lo = (int) Math.floor(pos), hi = (int) Math.ceil(pos);
        return s[lo] + (s[hi] - s[lo]) * (pos - lo);
    }

    private static double mb(long bytes) { return bytes / (1024.0 * 1024.0); }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static IncrementalSnapshotCollector.SnapshotResult collect(World w) {
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, WORLD, DIM,
                -16, 63, -16, 16, 65, 16, SLICE);
        int guard = 0;
        while (!c.isComplete() && guard++ < 10000) c.collectSlice(SLICE);
        if (!c.isComplete()) throw new IllegalStateException("collection did not complete");
        return c.build();
    }

    private record Stat(String name, double p50ms, double p95ms, double maxMs, double meanMs,
                        double allocMb, int ops) {}

    private static Stat stat(String name, long[] ns, long allocBytes) {
        double sum = 0;
        for (long v : ns) sum += v / 1e6;
        return new Stat(name, pct(ns, 0.5) / 1e6, pct(ns, 0.95) / 1e6,
                Arrays.stream(ns).max().orElse(0) / 1e6, sum / Math.max(1, ns.length),
                mb(allocBytes), ns.length);
    }

    private static Stat staticPlan(GeoPath3D api, EnvironmentSnapshot snap) {
        long[] ns = new long[REPS];
        long alloc0 = allocated();
        for (int i = 0; i < REPS; i++) {
            PlayerState p = player();
            MovementProfile profile = MinecraftPlayerProfiles.fromState(p);
            PlannerRequest req = api.request().start(p.feet()).goal(new Vector3(8.5, F, 0.5))
                    .profile(profile).environment(snap)
                    .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snap.worldBounds()))
                    .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build();
            long t0 = System.nanoTime();
            PlanOutput out = api.planOutput(req, 1L, null, null, 1000L);
            ns[i] = System.nanoTime() - t0;
            if (!out.executable()) throw new IllegalStateException("static plan failed: " + out.status());
        }
        return stat("static_plan_planOutput", ns, allocated() - alloc0);
    }

    private static Stat dynamicPlan(EnvironmentSnapshot snap, boolean withObstacle) {
        long[] ns = new long[REPS];
        long alloc0 = allocated();
        for (int i = 0; i < REPS; i++) {
            PlayerState p = player();
            MovementProfile profile = MinecraftPlayerProfiles.fromState(p, P,
                    new SnapshotMotionQuery(snap), true);
            ActionMotionChecker checker = new ActionMotionChecker(new CollisionWorld(snap), profile, true);
            CompactTemporalActionPlanner planner = new CompactTemporalActionPlanner(checker, profile, snap,
                    new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                            12000, 60, 5, 0.2, true));
            List<DynamicObstacle> obs = withObstacle
                    ? List.of(new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                            Transform3D.translation(new Vector3(5.5, F, 5.5)), Vector3.ZERO, 0, 600, 0.0))
                    : List.of();
            long t0 = System.nanoTime();
            var r = planner.plan(p.feet(), new Vector3(8.5, F, 0.5), 0, obs, 600);
            ns[i] = System.nanoTime() - t0;
            if (!r.success()) throw new IllegalStateException("dynamic plan failed: " + r.reason());
        }
        return stat(withObstacle ? "dynamic_plan_1obstacle" : "dynamic_plan_empty", ns, allocated() - alloc0);
    }

    private static Stat controllerTicks(World w, EnvironmentSnapshot snap, ChunkCoverage cov,
                                        RegionVersion version, io.geopath3d.path.Path path, int ticks) {
        long[] ns = new long[ticks];
        long alloc0 = allocated();
        PlayerState p = player();
        NavigationExecutionController controller = new NavigationExecutionController();
        var keys = RegionVersion.pathChunkKeys(path.waypoints(), 0.5);
        controller.start(new NavigationExecutionController.ExecutionHandle(1L, path, WORLD, DIM,
                version.subset(keys), cov));
        for (int i = 0; i < ticks; i++) {
            RegionVersion live = RegionVersion.captureForChunks(w, WORLD, DIM, keys);
            WorldStateSource.ChangeRange range = w.changesBetween(controller.handle().regionVersion().environmentVersion());
            long t0 = System.nanoTime();
            NavigationExecutionController.Output out = controller.tick(
                    new NavigationExecutionController.Input(p, WORLD, DIM, live, false, true, true, false,
                            System.nanoTime(), range.changes(), range.complete(), range, 0, 0, 0));
            ns[i] = System.nanoTime() - t0;
            if (out.state() != NavigationExecutionController.State.RUNNING
                    && out.state() != NavigationExecutionController.State.ARRIVED) {
                throw new IllegalStateException("controller tick state=" + out.state() + " note=" + out.note());
            }
        }
        return stat("controller_tick_with_gate", ns, allocated() - alloc0);
    }

    private static String fmt(Stat s) {
        return String.format(java.util.Locale.ROOT,
                "%-28s ops=%d p50=%.3fms p95=%.3fms max=%.3fms mean=%.3fms alloc=%.2fMB",
                s.name(), s.ops(), s.p50ms(), s.p95ms(), s.maxMs(), s.meanMs(), s.allocMb());
    }

    public static void main(String[] args) throws Exception {
        Path outDir = Path.of(args.length > 0 ? args[0] : "reports/benchmark/stage8");
        Files.createDirectories(outDir);
        World w = new World();
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        long heap0 = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();

        // ---- warmup: one full chain pass ----
        collect(w);
        EnvironmentSnapshot snap = collect(w).snapshot();
        PlanOutput warm = api.planOutput(api.request().start(player().feet()).goal(new Vector3(8.5, F, 0.5))
                .profile(MinecraftPlayerProfiles.fromState(player())).environment(snap)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snap.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build(), 1L, null, null, 1000L);
        if (!warm.executable()) throw new IllegalStateException("warmup plan failed");

        // ---- 1. snapshot collection ----
        long[] snapNs = new long[REPS];
        long snapAlloc0 = allocated();
        int slices = 0;
        for (int i = 0; i < REPS; i++) {
            IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, WORLD, DIM,
                    -16, 63, -16, 16, 65, 16, SLICE);
            long t0 = System.nanoTime();
            int guard = 0;
            while (!c.isComplete() && guard++ < 10000) c.collectSlice(SLICE);
            c.build();
            snapNs[i] = System.nanoTime() - t0;
            slices = guard;
        }
        Stat snapStat = stat("snapshot_collect_build", snapNs, allocated() - snapAlloc0);

        // ---- 2/3. static + dynamic plans ----
        Stat staticStat = staticPlan(api, snap);
        Stat dynEmpty = dynamicPlan(snap, false);
        Stat dynObstacle = dynamicPlan(snap, true);

        // ---- 4. controller ticks with gate ----
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, WORLD, DIM,
                -16, 63, -16, 16, 65, 16, SLICE);
        while (!c.isComplete()) c.collectSlice(SLICE);
        var built = c.build();
        EnvironmentSnapshot cSnap = built.snapshot();
        ChunkCoverage cov = built.coverage();
        RegionVersion ver = c.completedVersion();
        PlanOutput planOut = api.planOutput(api.request().start(player().feet()).goal(new Vector3(8.5, F, 0.5))
                .profile(MinecraftPlayerProfiles.fromState(player())).environment(cSnap)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, cSnap.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build(),
                1L, ver, null, 1000L);
        if (!planOut.executable()) throw new IllegalStateException("plan failed: " + planOut.status());
        Stat ctrlStat = controllerTicks(w, cSnap, cov, ver, planOut.path(), Math.max(20, REPS));

        // ---- 5. long-run stability loop ----
        long loopStartHeap = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        long gc0 = gcCount(), gcT0 = gcTime();
        long loopStart = System.nanoTime();
        long allocStart = allocated();
        long[] roundNs = new long[ROUNDS];
        StringBuilder timeline = new StringBuilder();
        for (int r = 0; r < ROUNDS; r++) {
            long t0 = System.nanoTime();
            IncrementalSnapshotCollector sc = new IncrementalSnapshotCollector(w, WORLD, DIM,
                    -16, 63, -16, 16, 65, 16, SLICE);
            while (!sc.isComplete()) sc.collectSlice(SLICE);
            EnvironmentSnapshot s = sc.build().snapshot();
            api.planOutput(api.request().start(player().feet()).goal(new Vector3(8.5, F, 0.5))
                    .profile(MinecraftPlayerProfiles.fromState(player())).environment(s)
                    .grid(GridSpec.uniform(Vector3.ZERO, 0.5, s.worldBounds()))
                    .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build(),
                    1L, null, null, 1000L);
            PlayerState p = player();
            MovementProfile prof = MinecraftPlayerProfiles.fromState(p, P, new SnapshotMotionQuery(s), true);
            ActionMotionChecker chk = new ActionMotionChecker(new CollisionWorld(s), prof, true);
            new CompactTemporalActionPlanner(chk, prof, s,
                    new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                            12000, 60, 5, 0.2, true)).plan(p.feet(), new Vector3(8.5, F, 0.5), 0, List.of(), 600);
            w.bump(-12, 12);
            roundNs[r] = System.nanoTime() - t0;
            if ((r + 1) % Math.max(1, ROUNDS / 6) == 0) {
                // Sample the RETAINED heap: force a collection first so garbage accumulated
                // during the round is not mistaken for a leak.
                System.gc();
                try { Thread.sleep(30); } catch (InterruptedException ignored) { }
                long heap = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
                timeline.append(String.format(java.util.Locale.ROOT,
                        "round=%d heap=%.1fMB gcCount=%d gcTimeMs=%d threads=%d%n",
                        r + 1, mb(heap), gcCount() - gc0, gcTime() - gcT0,
                        ManagementFactory.getThreadMXBean().getThreadCount()));
            }
        }
        long loopWall = System.nanoTime() - loopStart;
        long loopAlloc = allocated() - allocStart;
        System.gc();
        try { Thread.sleep(30); } catch (InterruptedException ignored) { }
        long loopEndHeap = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        Stat loopStat = stat("stability_round", roundNs, loopAlloc);

        // ---- write report ----
        StringBuilder out = new StringBuilder();
        out.append("GeoPath3D stage 8 engine-side baseline benchmark\n");
        out.append("commit: ").append(System.getProperty("stage8.commit", "unknown")).append("\n");
        out.append(String.format(java.util.Locale.ROOT,
                "java: %s | os: %s %s | cpus: %d | maxHeapMB: %.0f%n",
                System.getProperty("java.version"), System.getProperty("os.name"),
                System.getProperty("os.arch"), Runtime.getRuntime().availableProcessors(),
                mb(Runtime.getRuntime().maxMemory())));
        out.append(String.format(java.util.Locale.ROOT,
                "config: reps=%d rounds=%d slice=%d region=33x3x33 blocks%n", REPS, ROUNDS, SLICE));
        out.append(fmt(snapStat)).append(" slices=").append(slices).append("\n");
        out.append(fmt(staticStat)).append("\n");
        out.append(fmt(dynEmpty)).append("\n");
        out.append(fmt(dynObstacle)).append("\n");
        out.append(fmt(ctrlStat)).append("\n");
        out.append(fmt(loopStat)).append("\n");
        out.append(String.format(java.util.Locale.ROOT,
                "stability: rounds=%d wall=%.1fs alloc=%.1fMB heapStart=%.1fMB heapEnd=%.1fMB heapGrowth=%.1fMB%n",
                ROUNDS, loopWall / 1e9, mb(loopAlloc), mb(loopStartHeap), mb(loopEndHeap),
                mb(loopEndHeap - loopStartHeap)));
        out.append("timeline:\n").append(timeline);
        String report = out.toString();
        Files.writeString(outDir.resolve("stage8-baseline.txt"), report);
        System.out.print(report);
    }
}
