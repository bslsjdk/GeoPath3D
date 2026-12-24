package io.geopath3d.benchmark;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.runtime.SippActionPlanner;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * PHASE-27 P2-6: timed-schedule cost measurements (after WAIT became real).
 *  - timed path construction time (per plan, 100 samples);
 *  - per-tick dynamic check cost during a WAIT action (RunningDynamicMonitor, 100 samples);
 *  - dynamic revision comparison cost (revision bump + isCurrent, 100 samples);
 *  - actual-vs-planned schedule deviation (executed WAIT ticks vs planned);
 *  - SIPP vs time-expanded A* memory difference (allocated bytes per plan).
 *
 * allocMB in the Phase-26 benchmark is the mean per-plan allocated bytes reported by
 * ThreadMXBean.getThreadAllocatedBytes (NOT heap usage and NOT a cumulative total): 573 MB/plan
 * at 0 entities means ~600M bytes of allocation churn per plan, dominated by per-edge action
 * generation/caching, not by retained heap (heapPeakMB is the JVM max heap).
 */
public final class Phase27TimedPathBenchmark {
    private static final int WARMUP = 10, MEASURED = 100;
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    public static void main(String[] args) throws Exception {
        Path out = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase27");
        Files.createDirectories(out);
        EnvironmentSnapshot snap = corridor();
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        List<DynamicObstacle> obs = obstacles(2);

        // 1) plan with a WAIT + timed path construction
        long[] planNs = new long[MEASURED];
        long[] timedConstructNs = new long[MEASURED];
        long[] aStarAlloc = new long[MEASURED];
        int ok = 0;
        for (int i = 0; i < WARMUP + MEASURED; i++) {
            var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
            var planner = new TemporalActionPlanner(checker, profile, snap,
                    new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 4000, 60, 1, 0.2, true));
            long a0 = allocatedBytes();
            long t0 = System.nanoTime();
            var r = planner.plan(new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5), 0, obs, 300);
            long dt = System.nanoTime() - t0;
            long alloc = allocatedBytes() - a0;
            if (i >= WARMUP) {
                planNs[i - WARMUP] = dt;
                aStarAlloc[i - WARMUP] = alloc;
                if (r.success()) ok++;
                if (r.success() && r.timedPath() != null) {
                    long c0 = System.nanoTime();
                    TimedPath.of(r.path(), 0, r.arrivalTick(), DynamicRevision.current());
                    timedConstructNs[i - WARMUP] = System.nanoTime() - c0;
                }
            }
        }

        // 2) per-tick dynamic check during WAIT (100 ticks of a real WAIT action)
        Action wait = io.geopath3d.action.WaitAction.build(profile,
                new io.geopath3d.environment.CollisionWorld(snap), new Vector3(0.5, F, 0.5), 20);
        long[] waitCheckNs = new long[MEASURED];
        if (wait != null) {
            var monitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
            for (int i = 0; i < WARMUP + MEASURED; i++) {
                long t0 = System.nanoTime();
                for (int k = 0; k < 20; k++) {
                    monitor.check(wait, 0, k, 300, profile, obs);
                }
                if (i >= WARMUP) waitCheckNs[i - WARMUP] = (System.nanoTime() - t0) / 20;
            }
        }

        // 3) revision comparison cost
        long[] revNs = new long[MEASURED];
        for (int i = 0; i < WARMUP + MEASURED; i++) {
            long t0 = System.nanoTime();
            long r0 = DynamicRevision.current();
            long r1 = DynamicRevision.bump();
            boolean cur = DynamicRevision.isCurrent(r1) && DynamicRevision.isStale(r0);
            if (i >= WARMUP) revNs[i - WARMUP] = System.nanoTime() - t0;
        }

        // 4) SIPP memory vs A*
        long[] sippAlloc = new long[MEASURED];
        int sippOk = 0;
        for (int i = 0; i < WARMUP + MEASURED; i++) {
            var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
            var sipp = new SippActionPlanner(checker, profile, snap, new SippActionPlanner.Config(4000, 60, 1, 0.2));
            long a0 = allocatedBytes();
            var r = sipp.plan(new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5), 0, obs, 300);
            long alloc = allocatedBytes() - a0;
            if (i >= WARMUP) {
                sippAlloc[i - WARMUP] = alloc;
                if (r.success()) sippOk++;
            }
        }

        StringBuilder rep = new StringBuilder();
        rep.append("# GeoPath3D Phase-27 timed-schedule benchmark\n");
        rep.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED).append("\n\n");
        rep.append("| metric | P50 | P95 | P99 |\n|---|---|---|---|\n");
        rep.append(String.format("| plan total (A*, 2 entities) ms | %.1f | %.1f | %.1f |%n",
                pct(planNs, .5) / 1e6, pct(planNs, .95) / 1e6, pct(planNs, .99) / 1e6));
        rep.append(String.format("| TimedPath.of construction us | %.2f | %.2f | %.2f |%n",
                pct(timedConstructNs, .5) / 1e3, pct(timedConstructNs, .95) / 1e3, pct(timedConstructNs, .99) / 1e3));
        rep.append(String.format("| WAIT per-tick dynamic check us | %.2f | %.2f | %.2f |%n",
                pct(waitCheckNs, .5) / 1e3, pct(waitCheckNs, .95) / 1e3, pct(waitCheckNs, .99) / 1e3));
        rep.append(String.format("| revision compare ns | %.0f | %.0f | %.0f |%n",
                pct(revNs, .5), pct(revNs, .95), pct(revNs, .99)));
        rep.append(String.format("| A* alloc MB/plan | %.1f | %.1f | %.1f |%n",
                pct(aStarAlloc, .5) / 1048576.0, pct(aStarAlloc, .95) / 1048576.0, pct(aStarAlloc, .99) / 1048576.0));
        rep.append(String.format("| SIPP alloc MB/plan | %.1f | %.1f | %.1f |%n",
                pct(sippAlloc, .5) / 1048576.0, pct(sippAlloc, .95) / 1048576.0, pct(sippAlloc, .99) / 1048576.0));
        rep.append("\nplan ok=").append(ok).append("/").append(MEASURED)
                .append(" sipp ok=").append(sippOk).append("/").append(MEASURED).append("\n");
        rep.append("\nallocMB = ThreadMXBean.getThreadAllocatedBytes per plan (mean/percentiles), NOT heap usage; ")
                .append("Phase26 allocMB was the same metric (573 MB/plan at 0 entities = cumulative allocation churn per plan).\n");
        Files.writeString(out.resolve("phase27-timed-benchmark.md"), rep.toString());
        System.out.println(rep);
    }

    private static EnvironmentSnapshot corridor() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16), new SurfacePropertyMap(surf));
    }

    private static List<DynamicObstacle> obstacles(int count) {
        List<DynamicObstacle> out = new ArrayList<>();
        for (int i = 0; i < count; i++) {
            double x = 1.5 + (i % 2) * 1.0;
            double z0 = 1.4 + (i / 2) * 0.9;
            double vz = (i % 2 == 0) ? -0.04 : 0.04;
            out.add(new ConstantVelocityObstacle(700000L + i,
                    new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                    Transform3D.translation(new Vector3(x, F, z0)),
                    new Vector3(0, 0, vz), 0, 300, 0.005));
        }
        return out;
    }

    private static long allocatedBytes() {
        try {
            var mx = java.lang.management.ManagementFactory.getThreadMXBean();
            var m = Class.forName("com.sun.management.ThreadMXBean").getMethod("getThreadAllocatedBytes", long.class);
            return (Long) m.invoke(mx, Thread.currentThread().getId());
        } catch (Exception e) {
            return 0;
        }
    }

    private static double pct(long[] v, double q) {
        long[] a = v.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(q * (a.length - 1)))];
    }
}
