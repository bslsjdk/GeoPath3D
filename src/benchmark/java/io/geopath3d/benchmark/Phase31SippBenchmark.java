package io.geopath3d.benchmark;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.CompactSippActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.SippActionPlanner;

import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

/**
 * PHASE-31 benchmark: reference SippActionPlanner (exact double state identity) vs
 * CompactSippActionPlanner (1e-9 quantized state identity + quantized safe-interval cache).
 *
 * Four fixed scenarios: ordinary, large state space, dense dynamic obstacles, long window.
 * Reports P50/P95/P99 planning time, state counts, queue operations, dynamic checks,
 * per-plan allocation (ThreadMXBean) and live heap after planning.
 *
 * Usage: java ... Phase31SippBenchmark [outputDir] (default reports/benchmark/phase31)
 * Properties: -Dbench.reps=5 -Dbench.maxExp=15000
 */
public final class Phase31SippBenchmark {
    private static final int REPS = Integer.getInteger("bench.reps", 5);
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static long allocated() {
        var mx = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return mx.getThreadAllocatedBytes(Thread.currentThread().getId());
    }

    private static double pct(long[] v, double q) {
        long[] s = v.clone();
        Arrays.sort(s);
        double pos = q * (s.length - 1);
        int lo = (int) Math.floor(pos), hi = (int) Math.ceil(pos);
        return s[lo] + (s[hi] - s[lo]) * (pos - lo);
    }

    private static EnvironmentSnapshot openMap(double minX, double minZ, double maxX, double maxZ) {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        int x0 = (int) Math.floor(minX), z0 = (int) Math.floor(minZ);
        int x1 = (int) Math.ceil(maxX), z1 = (int) Math.ceil(maxZ);
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(minX, 63, minZ, maxX, 81, maxZ),
                new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot sippMap(long seed) {
        Random rnd = new Random(seed);
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -8; x <= 8; x++)
            for (int z = -8; z <= 8; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long id = 50000;
        int walls = 2 + rnd.nextInt(3);
        for (int i = 0; i < walls; i++) {
            int x = 2 + rnd.nextInt(4);
            int z = -2 + rnd.nextInt(5);
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 64, z, x + 1, 65, z + 1)),
                    Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, 63, -8, 9, 80, 9), new SurfacePropertyMap(surf));
    }

    private static List<DynamicObstacle> moving(long seed, int n, long from, long to) {
        Random rnd = new Random(seed * 31 + 7);
        List<DynamicObstacle> out = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            double x = 2 + rnd.nextInt(4);
            double z = 3 + rnd.nextDouble() * 3;
            double vz = -(0.08 + rnd.nextDouble() * 0.12);
            out.add(new ConstantVelocityObstacle(700000L + i,
                    new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                    Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, vz), from, to, 0.0));
        }
        return out;
    }

    private static DynamicObstacle stationary(long id, double x, double z, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, 0), from, to, 0.0);
    }

    private record Result(String variant, boolean ok, long arrival, int positionStates, int expanded,
                          int queuePushes, int dynamicChecks, double p50, double p95, double p99,
                          double allocMb, double liveHeapMb) {}

    private static Result measure(EnvironmentSnapshot snap, Vector3 s, Vector3 g, List<DynamicObstacle> obs,
                                  long window, int maxExp, boolean compact) throws Exception {
        long[] times = new long[REPS];
        long allocSum = 0, liveSum = 0;
        int states = 0, expanded = 0, pushes = 0, dyn = 0;
        long arrival = -1;
        boolean ok = false;
        for (int i = 0; i < REPS; i++) {
            var prof = MinecraftPlayerProfiles.fromState(
                    PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                    P, new SnapshotMotionQuery(snap), true);
            var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
            System.gc();
            Thread.sleep(80);
            long before = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
            long a0 = allocated();
            long t0 = System.nanoTime();
            if (!compact) {
                var p = new SippActionPlanner(checker, prof, snap, new SippActionPlanner.Config(maxExp, 40, 5, 0.2));
                var r = p.plan(s, g, 0, obs, window);
                ok = r.success();
                arrival = r.arrivalTick();
                states = p.diagnostics().positionStates();
                expanded = p.diagnostics().expandedStates();
                pushes = p.diagnostics().queuePushes();
                dyn = p.diagnostics().dynamicChecks();
            } else {
                var p = new CompactSippActionPlanner(checker, prof, snap, new CompactSippActionPlanner.Config(maxExp, 40, 5, 0.2));
                var r = p.plan(s, g, 0, obs, window);
                ok = r.success();
                arrival = r.arrivalTick();
                states = p.diagnostics().positionStates();
                expanded = p.diagnostics().expandedStates();
                pushes = p.diagnostics().queuePushes();
                dyn = p.diagnostics().dynamicChecks();
            }
            times[i] = (System.nanoTime() - t0) / 1_000_000;
            allocSum += allocated() - a0;
            long after = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
            liveSum += Math.max(0, after - before);
        }
        return new Result(compact ? "compact" : "reference", ok, arrival, states, expanded, pushes, dyn,
                pct(times, 0.5), pct(times, 0.95), pct(times, 0.99), allocSum / (double) REPS / 1e6,
                liveSum / (double) REPS / 1e6);
    }

    private static void run(String name, EnvironmentSnapshot snap, Vector3 s, Vector3 g,
                            List<DynamicObstacle> obs, long window, int maxExp, List<Result> out) throws Exception {
        Result ref = measure(snap, s, g, obs, window, maxExp, false);
        Result cmp = measure(snap, s, g, obs, window, maxExp, true);
        out.add(ref);
        out.add(cmp);
        System.out.println("=== " + name + " (reps=" + REPS + ") ===");
        for (Result r : new Result[]{ref, cmp}) {
            System.out.printf("%s ok=%s arrival=%d positionStates=%d expanded=%d queuePushes=%d dynamicChecks=%d%n",
                    r.variant(), r.ok(), r.arrival(), r.positionStates(), r.expanded(), r.queuePushes(), r.dynamicChecks());
            System.out.printf("%s time ms P50=%.1f P95=%.1f P99=%.1f | alloc MB/plan=%.1f | liveHeap MB=%.1f%n",
                    r.variant(), r.p50(), r.p95(), r.p99(), r.allocMb(), r.liveHeapMb());
        }
    }

    public static void main(String[] args) throws Exception {
        String dir = args.length > 0 ? args[0] : "reports/benchmark/phase31";
        Files.createDirectories(Path.of(dir));
        List<Result> all = new ArrayList<>();
        StringBuilder json = new StringBuilder("[\n");
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        String[] names = {"ordinary", "large_state_space", "dense_dynamic", "long_window"};
        EnvironmentSnapshot[] snaps = {sippMap(2), sippMap(3), sippMap(7), openMap(-2, -2, 6, 6)};
        List<List<DynamicObstacle>> obss = List.of(
                moving(2, 1, 0, 180), moving(3, 2, 0, 180), moving(7, 3, 0, 180),
                List.of(stationary(1, 2.0, 2.0, 100, 400)));
        Vector3[] goals = {g, g, g, new Vector3(4.5, F, 4.5)};
        long[] windows = {180, 180, 180, 400};
        int[] maxExps = {15000, 15000, 15000, 8000};
        for (int i = 0; i < names.length; i++) {
            int start = all.size();
            run(names[i], snaps[i], s, goals[i], obss.get(i), windows[i], maxExps[i], all);
            for (int j = start; j < all.size(); j++) {
                Result r = all.get(j);
                json.append("  {\"scenario\":\"").append(names[i]).append("\",\"variant\":\"").append(r.variant())
                        .append("\",\"ok\":").append(r.ok()).append(",\"arrival\":").append(r.arrival())
                        .append(",\"positionStates\":").append(r.positionStates())
                        .append(",\"expanded\":").append(r.expanded())
                        .append(",\"queuePushes\":").append(r.queuePushes())
                        .append(",\"dynamicChecks\":").append(r.dynamicChecks())
                        .append(",\"p50Ms\":").append(r.p50()).append(",\"p95Ms\":").append(r.p95())
                        .append(",\"p99Ms\":").append(r.p99()).append(",\"allocMbPerPlan\":").append(r.allocMb())
                        .append(",\"liveHeapMb\":").append(r.liveHeapMb()).append("}")
                        .append(j + 1 < all.size() ? "," : "").append('\n');
            }
        }
        json.append("]\n");
        Files.writeString(Path.of(dir, "phase31-sipp-benchmark.json"), json.toString());
        System.out.println("wrote " + Path.of(dir, "phase31-sipp-benchmark.json"));
    }
}
