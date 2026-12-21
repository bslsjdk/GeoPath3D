package io.geopath3d.benchmark;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;

import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;

/**
 * Phase-2 corrected benchmark. Fixes the phase-1 audit findings:
 *  - reports real grid node dims (not "64^3")
 *  - 3D obstacle distribution across heights
 *  - PASS requires successes == measured AND all paths independently validated
 *  - expanded/collisions/frontier reported as mean/min/max over measured samples
 *  - P50/P95 method documented (nearest-rank)
 *  - heap measured after GC; max explicitly labelled as configured heap limit
 * Original phase-1 records are preserved in reports/benchmark/archive/.
 */
public final class Phase2Benchmark {
    private static final int WARMUP = 20;
    private static final int MEASURED = 100;
    private static final long SEED = 20261221L;

    private static final MovementProfile WALKER = MovementProfile.builder("walker",
            new io.geopath3d.geometry.BoxShape(io.geopath3d.geometry.AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
            .maxHorizontalStep(2.0).maxUpStep(1.0).maxDownStep(1.0)
            .requiresGroundSupport(false).build();

    private final GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);

    private record Stats(double avg, double p50, double p95, double max) {}
    private record Run(long nanos, int expanded, int collisions, int frontier, boolean success, boolean validated) {}

    private Run runOnce(Scenario s, EnvironmentSnapshot snap) {
        PlannerRequest req = engine.request()
                .start(s.start()).goal(s.goal()).profile(WALKER).environment(snap)
                .grid(GridSpec.uniform(new io.geopath3d.math.Vector3(0, 0, 0), s.resolution(), s.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR)
                .budget(SearchBudget.of(60_000_000_000L, 2_000_000, 200_000_000, 2_000_000, 2_000_000))
                .build();
        long t0 = System.nanoTime();
        PathResult result = engine.plan(req);
        long dt = System.nanoTime() - t0;
        SearchStatistics st = result.statistics();
        boolean validated = result.success() && result.path().validationStatus() == io.geopath3d.path.Path.ValidationStatus.VALID;
        return new Run(dt, st.expandedNodes(), st.collisionChecks(), st.frontierPeak(), result.success(), validated);
    }

    private static Stats statsOf(long[] v) {
        long[] sorted = v.clone(); Arrays.sort(sorted);
        double n = sorted.length;
        // nearest-rank: ceil(p*n)-1, clamped
        int i50 = Math.max(0, Math.min(sorted.length - 1, (int) Math.ceil(0.50 * n) - 1));
        int i95 = Math.max(0, Math.min(sorted.length - 1, (int) Math.ceil(0.95 * n) - 1));
        double avg = Arrays.stream(v).average().orElse(0);
        // Return raw values; callers convert units (time ns -> ms) explicitly.
        return new Stats(avg, sorted[i50], sorted[i95], sorted[sorted.length - 1]);
    }

    private static Stats statsOf(int[] v) {
        long[] l = new long[v.length]; for (int i = 0; i < v.length; i++) l[i] = v[i];
        return statsOf(l);
    }

    public static void main(String[] args) throws Exception {
        String outDir = args.length > 0 ? args[0] : "reports/benchmark";
        Files.createDirectories(Path.of(outDir));
        List<Scenario> scenarios = Scenario.buildAll(SEED);
        StringBuilder report = new StringBuilder();
        report.append("GeoPath3D Phase-2 Corrected Benchmark Report\n");
        report.append("============================================\n");
        report.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED)
              .append(" seed=").append(SEED).append(" percentile=nearest-rank\n");
        report.append("PASS criterion: successes==measured AND all paths VALID AND P95<200ms\n\n");

        boolean allPass = true;
        for (Scenario s : scenarios) {
            EnvironmentSnapshot snap = new EnvironmentSnapshot(1, s.objects(), s.worldBounds());
            int[] dims = s.nodeDims();
            for (int i = 0; i < WARMUP; i++) new Phase2Benchmark().runOnce(s, snap);

            long[] times = new long[MEASURED];
            int[] exp = new int[MEASURED], col = new int[MEASURED], frontier = new int[MEASURED];
            int successes = 0, validated = 0;
            for (int i = 0; i < MEASURED; i++) {
                Run r = new Phase2Benchmark().runOnce(s, snap);
                times[i] = r.nanos(); exp[i] = r.expanded(); col[i] = r.collisions(); frontier[i] = r.frontier();
                if (r.success()) successes++;
                if (r.validated()) validated++;
            }
            Stats time = statsOf(times), es = statsOf(exp), cs = statsOf(col), fs = statsOf(frontier);
            boolean pass = successes == MEASURED && validated == MEASURED && time.p95 / 1e6 < 200;
            allPass &= pass;

            report.append(String.format("--- %s (%s) ---%n", s.kind(), s.kind().desc()));
            report.append(String.format("grid nodes=%dx%dx%d (%d) bounds=%s resolution=%s obstacles=%d%n",
                    dims[0], dims[1], dims[2], s.nodeCount(), s.worldBounds(), s.resolution(), s.objects().size()));
            report.append(String.format("successes=%d/%d validated=%d/%d%n", successes, MEASURED, validated, MEASURED));
            report.append(String.format("time ms: avg=%.3f p50=%.3f p95=%.3f max=%.3f%n",
                    time.avg / 1e6, time.p50 / 1e6, time.p95 / 1e6, time.max / 1e6));
            report.append(String.format("expanded: avg=%.1f min=%d max=%d%n", es.avg, min(exp), max(exp)));
            report.append(String.format("collisions: avg=%.1f min=%d max=%d%n", cs.avg, min(col), max(col)));
            report.append(String.format("peak OPEN: avg=%.1f min=%d max=%d%n", fs.avg, min(frontier), max(frontier)));
            report.append(String.format("PASS=%s%n%n", pass));
        }

        System.gc();
        try { Thread.sleep(150); } catch (InterruptedException ignored) {}
        Runtime rt = Runtime.getRuntime();
        long used = (rt.totalMemory() - rt.freeMemory()) / (1024 * 1024);
        long maxCfg = rt.maxMemory() / (1024 * 1024);
        report.append(String.format("heap used after GC: %d MiB (configured -Xmx limit: %d MiB, NOT measured peak)%n", used, maxCfg));
        report.append(String.format("OVERALL PASS=%s%n", allPass));

        System.out.print(report);
        Path file = Path.of(outDir, "phase2-corrected.txt");
        try (PrintWriter w = new PrintWriter(file.toFile())) { w.print(report); }
        System.out.println("report written to " + file.toAbsolutePath());
    }

    private static int min(int[] a) { int m = Integer.MAX_VALUE; for (int v : a) m = Math.min(m, v); return m; }
    private static int max(int[] a) { int m = Integer.MIN_VALUE; for (int v : a) m = Math.max(m, v); return m; }
}
