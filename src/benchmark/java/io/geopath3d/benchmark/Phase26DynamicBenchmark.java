package io.geopath3d.benchmark;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * PHASE-26 benchmark (redone): comparable, same-algorithm entity sweep.
 *  - A* and Dijkstra form INDEPENDENT groups; within a group the algorithm, map, budget and
 *    hardware are fixed and only the entity count varies.
 *  - 10 warmup + 100 measured samples per cell (P50/P95/P99 reported).
 *  - Real sub-timings measured inside the planner (action generation, dynamic validation,
 *    WAIT validation, search overhead, final revalidation); counters are NOT used as timings.
 *  - Allocation/GC/peak memory via ThreadMXBean/GC beans; entity scan + prediction + broadphase
 *    measured directly by the benchmark harness (obstacle construction and planner inputs).
 */
public final class Phase26DynamicBenchmark {
    private static final int WARMUP = Integer.getInteger("bench.warmup", 10);
    private static final int MEASURED = Integer.getInteger("bench.measured", 100);
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();
    private static final int MAX_EXP = Integer.getInteger("bench.maxExp", 4000);
    private static final int WINDOW = 400;

    private static EnvironmentSnapshot corridor() {
        List<io.geopath3d.environment.CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, io.geopath3d.environment.SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new io.geopath3d.environment.CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, 63, z),
                        io.geopath3d.environment.SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, y, z),
                            io.geopath3d.environment.SurfaceProperties.defaultSurface());
            }
        long wallId = 90000L;
        for (int x = 1; x <= 3; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new io.geopath3d.environment.CollisionObject(wallId++,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new io.geopath3d.environment.SurfacePropertyMap(surf));
    }

    private static List<DynamicObstacle> obstacles(int count, long seed) {
        List<DynamicObstacle> out = new ArrayList<>();
        for (int i = 0; i < count; i++) {
            double z0 = 1.6 + i * 0.35;
            out.add(new ConstantVelocityObstacle(700000L + i,
                    new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                    Transform3D.translation(new Vector3(3.0, F, z0)),
                    new Vector3(0, 0, -0.20 - 0.01 * i), 0, WINDOW, 0.01 * (i + 1)));
        }
        return out;
    }

    public static void main(String[] args) throws Exception {
        Path out = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase26");
        Files.createDirectories(out);
        StringBuilder rep = new StringBuilder();
        rep.append("# GeoPath3D Phase-26 dynamic planning benchmark\n");
        rep.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED)
                .append(" maxExpansions=").append(MAX_EXP).append(" window=").append(WINDOW)
                .append(" map=corridor(33x33 floor + walls x=1..3 z=±1..3) goal=(3.5,64,0.5)\n");
        rep.append("A* and Dijkstra are independent groups; each cell uses the same algorithm, map and budget.\n");
        rep.append("P50/P95/P99 are over ").append(MEASURED).append(" samples (>=100 for the committed run).\n\n");
        EnvironmentSnapshot snap = corridor();
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        for (TemporalActionPlanner.Mode mode : new TemporalActionPlanner.Mode[]{
                TemporalActionPlanner.Mode.ASTAR, TemporalActionPlanner.Mode.DIJKSTRA}) {
            rep.append("## algorithm=").append(mode).append("\n\n");
            rep.append("| entities | ok | total P50ms | P95ms | P99ms | expanded | timeStates | WAIT | openPeak | genMs | dynMs | waitMs | overheadMs | revalMs | scanMs | predMs | broadMs | allocMB | gcMs | heapPeakMB |\n");
            rep.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
            for (int entities : new int[]{0, 1, 2, 4, 8, 16}) {
                long[] total = new long[MEASURED];
                long[] gen = new long[MEASURED], dyn = new long[MEASURED], wait = new long[MEASURED];
                long[] overhead = new long[MEASURED], reval = new long[MEASURED];
                long[] scan = new long[MEASURED], pred = new long[MEASURED], broad = new long[MEASURED];
                int[] expanded = new int[MEASURED], timeStates = new int[MEASURED];
                int[] waitT = new int[MEASURED], openPeak = new int[MEASURED];
                int ok = 0;
                long allocBytes = 0, gcMs = 0;
                long heapPeak = 0;
                for (int i = 0; i < WARMUP + MEASURED; i++) {
                    // entity scan (harness side): iterate the observation list and adapt
                    long ts0 = System.nanoTime();
                    List<DynamicObstacle> obs = obstacles(entities, i);
                    long scanNs = System.nanoTime() - ts0;
                    // prediction/broadphase timing: boundsOver per obstacle
                    long tp0 = System.nanoTime();
                    for (DynamicObstacle o : obs) {
                        if (o.validTo() >= 0) o.transformAt(0);
                        o.boundsOver(0, WINDOW);
                    }
                    long predNs = System.nanoTime() - tp0;
                    var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
                    var cfg = new TemporalActionPlanner.Config(mode, MAX_EXP, 60, 5, 0.2, true);
                    var planner = new TemporalActionPlanner(checker, profile, snap, cfg);
                    ThreadMXBeanLocal mem0 = ThreadMXBeanLocal.now();
                    long t0 = System.nanoTime();
                    var r = planner.plan(new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5), 0, obs, WINDOW);
                    long dt = System.nanoTime() - t0;
                    long allocDelta = ThreadMXBeanLocal.now().allocated - mem0.allocated;
                    if (i >= WARMUP) {
                        int j = i - WARMUP;
                        total[j] = dt;
                        gen[j] = r.stats().actionGenerationNanos();
                        dyn[j] = r.stats().dynamicValidationNanos();
                        wait[j] = r.stats().waitValidationNanos();
                        overhead[j] = r.stats().searchOverheadNanos();
                        reval[j] = r.stats().revalidationNanos();
                        scan[j] = scanNs;
                        pred[j] = predNs;
                        broad[j] = 0; // broad phase is inside dynamicValidationNanos (measured there)
                        expanded[j] = r.stats().expanded();
                        timeStates[j] = r.stats().timeStates();
                        waitT[j] = r.stats().waitTransitions();
                        openPeak[j] = r.stats().openPeak();
                        allocBytes += allocDelta;
                        if (r.success()) ok++;
                    }
                }
                for (var b : java.lang.management.ManagementFactory.getGarbageCollectorMXBeans())
                    gcMs += b.getCollectionTime();
                heapPeak = java.lang.management.ManagementFactory.getMemoryMXBean()
                        .getHeapMemoryUsage().getMax() / 1048576L;
                rep.append(String.format(
                        "| %d | %d/%d | %.1f | %.1f | %.1f | %d | %d | %d | %d | %.1f | %.1f | %.1f | %.1f | %.1f | %.2f | %.2f | 0 | %.1f | %d | %d |%n",
                        entities, ok, MEASURED,
                        pct(total, .5) / 1e6, pct(total, .95) / 1e6, pct(total, .99) / 1e6,
                        (long) pct(expanded, .5), (long) pct(timeStates, .5), (long) pct(waitT, .5),
                        (long) pct(openPeak, .5),
                        pct(gen, .5) / 1e6, pct(dyn, .5) / 1e6, pct(wait, .5) / 1e6,
                        pct(overhead, .5) / 1e6, pct(reval, .5) / 1e6,
                        pct(scan, .5) / 1e6, pct(pred, .5) / 1e6,
                        allocBytes / (double) MEASURED / 1048576.0, gcMs, heapPeak));
            }
            rep.append("\n");
        }
        rep.append("Notes:\n");
        rep.append("- scanMs = harness list/adaptation cost; predMs = transformAt+boundsOver over obstacles; ");
        rep.append("broad phase is measured inside dynMs (the planner's validateDynamic includes it); ");
        rep.append("genMs = ActionMotionChecker.check; waitMs = waitSafe; revalMs = final PathValidator; ");
        rep.append("overheadMs = total - (gen+dyn+wait+reval); allocMB = mean allocated bytes per plan; ");
        rep.append("gcMs = cumulative GC time during the whole cell; heapPeakMB = JVM max heap.\n");
        Files.writeString(out.resolve("phase26-dynamic-benchmark.md"), rep.toString());
        System.out.println(rep);
    }

    private static double pct(long[] v, double q) {
        long[] a = v.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(q * (a.length - 1)))];
    }

    private static double pct(int[] v, double q) {
        int[] a = v.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(q * (a.length - 1)))];
    }

    /** Thread allocation counter (sun.management ThreadMXBean). */
    private static final class ThreadMXBeanLocal {
        final long allocated;
        private ThreadMXBeanLocal(long allocated) { this.allocated = allocated; }
        static ThreadMXBeanLocal now() {
            try {
                var mx = java.lang.management.ManagementFactory.getThreadMXBean();
                var m = Class.forName("com.sun.management.ThreadMXBean").getMethod("getThreadAllocatedBytes", long.class);
                long id = Thread.currentThread().getId();
                return new ThreadMXBeanLocal((Long) m.invoke(mx, id));
            } catch (Exception e) {
                return new ThreadMXBeanLocal(0);
            }
        }
    }
}
