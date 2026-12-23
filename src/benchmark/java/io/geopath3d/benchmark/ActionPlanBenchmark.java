package io.geopath3d.benchmark;

import io.geopath3d.action.ActionOptimization;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;

import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-22 action-model planning benchmark. 7 scenarios (flat, obstacle, stairs, jump,
 * mixed stairs+jump, no-path, many failing candidates). Each scenario: 5 warmup + 30 measured
 * runs (P99 only reported once the measured count reaches 100; here it is marked not-reported),
 * identical world/start/goal/budget/params per run. Planning only: world build and snapshot
 * creation happen once before timing. Reports per-scenario P50/P95/P99, peak heap, GC counts,
 * expanded/generated/accepted/rejected edges, simulation/verification ticks, cache hits and the
 * phase timing breakdown T_plan = T_candidate + T_sim + T_verify + T_search + T_reconstruct.
 * Runs both the baseline (filter+failure-cache off) and the optimized configuration.
 */
public final class ActionPlanBenchmark {
    private static final int WARMUP = 5;
    private static final int MEASURED = 30;
    private static final double F = 64.0;

    private record Scenario(String name, EnvironmentSnapshot snapshot, Vector3 start, Vector3 goal,
                            MovementProfile profile, boolean expectPath) {}

    public static void main(String[] args) throws Exception {
        Path outDir = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase22");
        Files.createDirectories(outDir);
        List<Scenario> scenarios = buildScenarios();
        StringBuilder report = new StringBuilder();
        report.append("# GeoPath3D Phase-22 action planning benchmark\n");
        report.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED)
                .append(" p99=only-when-measured>=100 (not reported here) percentile=nearest-rank\n");
        report.append("jvm=").append(System.getProperty("java.version")).append(" maxHeap=")
                .append(Runtime.getRuntime().maxMemory()).append("\n\n");
        for (boolean baseline : new boolean[]{true, false}) {
            ActionOptimization.setBaseline(baseline);
            report.append(baseline ? "## baseline (pre-filter + failure cache disabled)\n" : "## optimized\n");
            for (Scenario sc : scenarios) {
                report.append(runScenario(sc)).append("\n");
            }
            report.append("\n");
        }
        ActionOptimization.setBaseline(false);
        Files.writeString(outDir.resolve("action-plan-benchmark.md"), report.toString());
        System.out.println(report);
    }

    private static List<Scenario> buildScenarios() {
        MotionParameters p = MotionParameters.minecraftDefaults();
        MovementProfile profile = MovementProfile.builder("mc_player",
                        new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(0.5).maxUpStep(0.6).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05).motion(p).build();
        List<Scenario> list = new ArrayList<>();
        // 1 flat straight
        list.add(sc("flat", floorOnly().snapshot(), new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), profile, true));
        // 2 obstacle detour
        {
            Env e = floorOnly();
            e.box(-2, F, 2, 2, F + 2, 3);
            list.add(sc("obstacle", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), profile, true));
        }
        // 3 multi stairs
        {
            Env e = floorOnly();
            e.box(-2, F, 1, 2, F + 0.5, 2);
            e.box(-2, F, 2, 2, F + 1.0, 3);
            e.box(-2, F, 3, 2, F + 1.5, 4);
            list.add(sc("stairs", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.5, 3.5), profile, true));
        }
        // 4 single jump
        {
            Env e = floorOnly();
            e.box(-2, F, 1, 2, F + 1.0, 4);
            list.add(sc("jump", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 2.5), profile, true));
        }
        // 5 stairs + jump mixed
        {
            Env e = floorOnly();
            e.box(-2, F, 1, 2, F + 0.5, 2);
            e.box(-2, F, 2, 2, F + 1.5, 4);
            list.add(sc("mixed", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.5, 3.5), profile, true));
        }
        // 6 no path (2-block gap)
        {
            Env e = new Env();
            e.box(-2, F - 1, -2, 2, F, 1);
            e.box(-2, F - 1, 3, 2, F, 6);
            list.add(sc("nopath", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 4.5), profile, false));
        }
        // 7 many failing candidates (alternating pillars around the goal corridor)
        {
            Env e = floorOnly();
            for (int x = 1; x <= 6; x++)
                for (int z = -3; z <= 3; z += 2)
                    e.box(x, F, z, x + 1, F + 2.0, z + 1);
            list.add(sc("many-failing", e.snapshot(), new Vector3(0.5, F, 0.5), new Vector3(5.5, F, 2.5), profile, true));
        }
        return list;
    }

    private static Scenario sc(String name, EnvironmentSnapshot snap, Vector3 start, Vector3 goal,
                               MovementProfile profile, boolean expectPath) {
        return new Scenario(name, snap, start, goal, profile, expectPath);
    }

    private static final class Env {
        final List<CollisionObject> objects = new ArrayList<>();
        long next = 1;
        void box(double x0, double y0, double z0, double x1, double y1, double z1) {
            objects.add(new CollisionObject(next++, new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1)), Transform3D.IDENTITY));
        }
        EnvironmentSnapshot snapshot() {
            return new EnvironmentSnapshot(1, objects, AABB.of(-32, -16, -32, 32, 128, 32));
        }
    }

    private static Env floorOnly() {
        Env e = new Env();
        e.box(-8, F - 1, -8, 8, F, 8);
        return e;
    }

    private static String runScenario(Scenario sc) {
        GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GridSpec grid = GridSpec.uniform(new Vector3(-16, F - 2, -16), 0.5, sc.snapshot().worldBounds());
        long[] nanos = new long[MEASURED];
        long peakHeap = 0;
        PathResult last = null;
        long[] gcBefore = gcCounts();
        List<Double> cand = new ArrayList<>(), sim = new ArrayList<>(), ver = new ArrayList<>(),
                search = new ArrayList<>(), recon = new ArrayList<>();
        long expanded = 0, generated = 0, accepted = 0, rejected = 0, simTicks = 0, verifyTicks = 0,
                cacheHits = 0, failHits = 0, filtered = 0;
        for (int i = 0; i < WARMUP + MEASURED; i++) {
            PlannerRequest req = engine.request().start(sc.start()).goal(sc.goal()).profile(sc.profile())
                    .environment(sc.snapshot()).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                    .budget(SearchBudget.unlimited()).build();
            long t0 = System.nanoTime();
            PathResult r = engine.plan(req);
            long dt = System.nanoTime() - t0;
            if (i >= WARMUP) {
                nanos[i - WARMUP] = dt;
                last = r;
                peakHeap = Math.max(peakHeap, Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory());
                var st = r.statistics();
                cand.add(st.candidateNanos() / 1e6);
                sim.add(st.simulationNanos() / 1e6);
                ver.add(st.verificationNanos() / 1e6);
                search.add(st.searchNanos() / 1e6);
                recon.add(st.reconstructNanos() / 1e6);
                expanded += st.expandedNodes();
                generated += st.actionGeneratedEdges();
                accepted += st.actionAcceptedEdges();
                rejected += st.actionRejectedEdges();
                simTicks += st.simTicks();
                verifyTicks += st.verifyTicks();
                cacheHits += st.actionCacheHits();
                failHits += st.failureCacheHits();
                filtered += st.candidateFiltered();
            }
        }
        long[] gcAfter = gcCounts();
        boolean ok = last != null && last.success() == sc.expectPath();
        double[] ms = new double[MEASURED];
        for (int i = 0; i < MEASURED; i++) ms[i] = nanos[i] / 1e6;
        return String.format("scenario=%s pathExpected=%s pathOk=%s%n  planP50=%.2fms planP95=%.2fms planP99=%s planMax=%.2fms%n"
                        + "  peakHeap=%d gcCount=%d gcTimeMs=%d%n"
                        + "  avgExpanded=%.1f avgGenerated=%.1f avgAccepted=%.1f avgRejected=%.1f avgFiltered=%.1f%n"
                        + "  avgSimTicks=%.1f avgVerifyTicks=%.1f avgCacheHits=%.1f avgFailureCacheHits=%.1f%n"
                        + "  T_plan_ms avg: candidate=%.2f simulation=%.2f verification=%.2f search=%.2f reconstruct=%.2f%n",
                sc.name(), sc.expectPath(), ok, pct(ms, 0.50), pct(ms, 0.95),
                MEASURED >= 100 ? String.format("%.2fms", pct(ms, 0.99)) : "not-reported(measured=" + MEASURED + "<100)",
                max(ms), peakHeap, (gcAfter[0] - gcBefore[0]), (gcAfter[1] - gcBefore[1]),
                expanded / (double) MEASURED, generated / (double) MEASURED, accepted / (double) MEASURED,
                rejected / (double) MEASURED, filtered / (double) MEASURED,
                simTicks / (double) MEASURED, verifyTicks / (double) MEASURED,
                cacheHits / (double) MEASURED, failHits / (double) MEASURED,
                avg(cand), avg(sim), avg(ver), avg(search), avg(recon));
    }

    private static double avg(List<Double> v) {
        double s = 0; for (double d : v) s += d; return v.isEmpty() ? 0 : s / v.size();
    }

    private static double max(double[] v) {
        double m = Double.NEGATIVE_INFINITY;
        for (double d : v) m = Math.max(m, d);
        return m;
    }

    private static double pct(double[] ms, double p) {
        double[] a = ms.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(p * (a.length - 1)))];
    }

    private static long[] gcCounts() {
        long count = 0, time = 0;
        for (var b : java.lang.management.ManagementFactory.getGarbageCollectorMXBeans()) {
            count += b.getCollectionCount();
            time += b.getCollectionTime();
        }
        return new long[]{count, time};
    }
}
