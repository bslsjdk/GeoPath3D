package io.geopath3d.benchmark;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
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
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;

import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-32 benchmark: reference TemporalActionPlanner (Phase27 WAIT/TimedPath semantics)
 * vs the integrated CompactTemporalActionPlanner used by the runtime dynamic A* path.
 *
 * Scenarios: Phase27 WAIT-required corridor, ordinary static map, dense dynamic obstacles,
 * long prediction window. Same input/config for both planners; reports P50/P95/P99,
 * state/expansion/generated/dynamicCheck/WAIT counts, per-plan allocation, live heap,
 * WAIT validity (zero displacement, grounded, zero control), TimedPath continuity and
 * dynamic revision consistency.
 *
 * Usage: java ... Phase32IntegrationBenchmark [outputDir] (default reports/benchmark/phase32)
 * Properties: -Dbench.reps=5
 */
public final class Phase32IntegrationBenchmark {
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

    private static EnvironmentSnapshot corridorMap() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long wallId = 90000L;
        for (int x = 1; x <= 5; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new CollisionObject(wallId++,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16), new SurfacePropertyMap(surf));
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

    private static DynamicObstacle movingBlocker() {
        return new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 9.3)), new Vector3(0, 0, -0.22), 0, 80, 0.0);
    }

    private static DynamicObstacle stationary(long id, double x, double z, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, 0), from, to, 0.0);
    }

    private record Result(String variant, boolean ok, long arrival, int positionStates, int expanded,
                          int generatedStates, int dynamicChecks, int waitTransitions, int waitActions,
                          int waitTicks, boolean waitZeroDisplacement, boolean waitGrounded, boolean waitZeroControl,
                          boolean timedContinuous, boolean timedRevisionCurrent,
                          double p50, double p95, double p99, double allocMb, double liveHeapMb) {}

    private static Result measure(EnvironmentSnapshot snap, Vector3 s, Vector3 g, List<DynamicObstacle> obs,
                                  long window, int maxExp, boolean compact) throws Exception {
        long[] times = new long[REPS];
        long allocSum = 0, liveSum = 0;
        boolean ok = false;
        long arrival = -1;
        int states = 0, expanded = 0, gen = 0, dyn = 0, waitTr = 0;
        int waitActions = 0, waitTicks = 0;
        boolean waitZeroDisp = true, waitGrounded = true, waitZeroCtrl = true;
        boolean timedCont = true, timedRev = true;
        for (int i = 0; i < REPS; i++) {
            var prof = MinecraftPlayerProfiles.fromState(
                    PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                    P, new SnapshotMotionQuery(snap), true);
            var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
            System.gc();
            Thread.sleep(60);
            long before = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
            long a0 = allocated();
            long t0 = System.nanoTime();
            io.geopath3d.path.Path path;
            TimedPath timed;
            if (!compact) {
                var p = new TemporalActionPlanner(checker, prof, snap,
                        new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, maxExp, 60, 5, 0.2, true));
                var r = p.plan(s, g, 0, obs, window);
                ok = r.success();
                arrival = r.arrivalTick();
                path = r.path();
                timed = r.timedPath();
                states = r.stats().positionStates();
                expanded = r.stats().expanded();
                gen = r.stats().generated();
                dyn = r.stats().dynamicChecks();
                waitTr = r.stats().waitTransitions();
            } else {
                var p = new CompactTemporalActionPlanner(checker, prof, snap,
                        new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR, maxExp, 60, 5, 0.2, true));
                var r = p.plan(s, g, 0, obs, window);
                ok = r.success();
                arrival = r.arrivalTick();
                path = r.path();
                timed = r.timedPath();
                states = r.stats().positionStates();
                expanded = r.stats().expanded();
                gen = r.stats().generated();
                dyn = r.stats().dynamicChecks();
                waitTr = r.stats().waitTransitions();
            }
            times[i] = (System.nanoTime() - t0) / 1_000_000;
            allocSum += allocated() - a0;
            long after = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
            liveSum += Math.max(0, after - before);
            if (ok && path != null) {
                int wa = 0, wt = 0;
                for (PathSegment seg : path.segments()) {
                    Action ac = seg.action();
                    if (ac == null || ac.kind() != ActionKind.WAIT) continue;
                    wa++;
                    wt += ac.ticks();
                    if (!ac.start().equals(ac.end())) waitZeroDisp = false;
                    for (var smp : ac.trajectory().samples()) {
                        if (!smp.onGround()) waitGrounded = false;
                        if (smp.control().forward() != 0.0 || smp.control().sideways() != 0.0 || smp.control().jumping())
                            waitZeroCtrl = false;
                    }
                }
                waitActions = wa;
                waitTicks = wt;
                if (timed == null) {
                    timedCont = false;
                } else {
                    long expect = timed.planStartTick();
                    for (TimedPath.Step st : timed.steps()) {
                        if (st.startTick() != expect) timedCont = false;
                        expect = st.endTick();
                    }
                    if (expect != timed.arrivalTick()) timedCont = false;
                    if (timed.dynamicRevision() != DynamicRevision.current()) timedRev = false;
                }
            }
        }
        return new Result(compact ? "compact" : "reference", ok, arrival, states, expanded, gen, dyn, waitTr,
                waitActions, waitTicks, waitZeroDisp, waitGrounded, waitZeroCtrl, timedCont, timedRev,
                pct(times, 0.5), pct(times, 0.95), pct(times, 0.99), allocSum / (double) REPS / 1e6,
                liveSum / (double) REPS / 1e6);
    }

    private static void run(String name, EnvironmentSnapshot snap, Vector3 s, Vector3 g,
                            List<DynamicObstacle> obs, long window, int maxExp, List<Result> all, StringBuilder json) throws Exception {
        Result ref = measure(snap, s, g, obs, window, maxExp, false);
        Result cmp = measure(snap, s, g, obs, window, maxExp, true);
        all.add(ref);
        all.add(cmp);
        System.out.println("=== " + name + " (reps=" + REPS + ") ===");
        for (Result r : new Result[]{ref, cmp}) {
            System.out.printf("%s ok=%s arrival=%d positionStates=%d expanded=%d generated=%d dynamicChecks=%d waitTransitions=%d waitActions=%d waitTicks=%d%n",
                    r.variant(), r.ok(), r.arrival(), r.positionStates(), r.expanded(), r.generatedStates(),
                    r.dynamicChecks(), r.waitTransitions(), r.waitActions(), r.waitTicks());
            System.out.printf("%s time ms P50=%.1f P95=%.1f P99=%.1f | alloc MB/plan=%.1f | liveHeap MB=%.1f | waitZeroDisp=%s waitGrounded=%s waitZeroCtrl=%s timedCont=%s timedRev=%s%n",
                    r.variant(), r.p50(), r.p95(), r.p99(), r.allocMb(), r.liveHeapMb(),
                    r.waitZeroDisplacement(), r.waitGrounded(), r.waitZeroControl(),
                    r.timedContinuous(), r.timedRevisionCurrent());
            json.append("  {\"scenario\":\"").append(name).append("\",\"variant\":\"").append(r.variant())
                    .append("\",\"ok\":").append(r.ok()).append(",\"arrival\":").append(r.arrival())
                    .append(",\"positionStates\":").append(r.positionStates())
                    .append(",\"expanded\":").append(r.expanded())
                    .append(",\"generatedStates\":").append(r.generatedStates())
                    .append(",\"dynamicChecks\":").append(r.dynamicChecks())
                    .append(",\"waitTransitions\":").append(r.waitTransitions())
                    .append(",\"waitActions\":").append(r.waitActions())
                    .append(",\"waitTicks\":").append(r.waitTicks())
                    .append(",\"waitZeroDisplacement\":").append(r.waitZeroDisplacement())
                    .append(",\"waitGrounded\":").append(r.waitGrounded())
                    .append(",\"waitZeroControl\":").append(r.waitZeroControl())
                    .append(",\"timedContinuous\":").append(r.timedContinuous())
                    .append(",\"timedRevisionCurrent\":").append(r.timedRevisionCurrent())
                    .append(",\"p50Ms\":").append(r.p50()).append(",\"p95Ms\":").append(r.p95())
                    .append(",\"p99Ms\":").append(r.p99()).append(",\"allocMbPerPlan\":").append(r.allocMb())
                    .append(",\"liveHeapMb\":").append(r.liveHeapMb()).append("},\n");
        }
    }

    public static void main(String[] args) throws Exception {
        String dir = args.length > 0 ? args[0] : "reports/benchmark/phase32";
        Files.createDirectories(java.nio.file.Path.of(dir));
        List<Result> all = new ArrayList<>();
        StringBuilder json = new StringBuilder("[\n");
        Vector3 s = new Vector3(0.5, F, 0.5);
        // 1) Phase27 WAIT-required corridor
        run("wait_required_corridor", corridorMap(), s, new Vector3(4.5, F, 0.5),
                List.of(movingBlocker()), 300, 20000, all, json);
        // 2) ordinary static map (smaller arena so the reference finishes inside the budget)
        run("ordinary_static", openMap(-2, -2, 6, 6), s, new Vector3(4.5, F, 4.5),
                List.of(), 200, 8000, all, json);
        // 3) dense dynamic obstacles
        run("dense_dynamic", openMap(-2, -2, 6, 6), s, new Vector3(4.5, F, 4.5),
                List.of(stationary(1, 3.0, 0.5, 20, 60), stationary(2, 3.0, 0.5, 80, 100),
                        stationary(3, 2.0, 2.5, 0, 120)), 240, 8000, all, json);
        // 4) long prediction window
        run("long_window", openMap(-2, -2, 6, 6), s, new Vector3(4.5, F, 4.5),
                List.of(stationary(1, 2.0, 2.0, 100, 400)), 400, 8000, all, json);
        json.append("]\n");
        Files.writeString(java.nio.file.Path.of(dir, "phase32-integration-benchmark.json"), json.toString());
        System.out.println("wrote " + java.nio.file.Path.of(dir, "phase32-integration-benchmark.json"));
    }
}
