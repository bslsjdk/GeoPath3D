package io.geopath3d.benchmark;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;

import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * Headless benchmark for the target scenario: 64x64x64 grid, 100 AABB obstacles, A*.
 * No JMH dependency: 20 warmup + 100 measured iterations, explicit statistics.
 * Run via Gradle 'benchmark' task or directly from the CLI in CI.
 */
public final class AStarBenchmark {
    private static final int WARMUP = 20;
    private static final int MEASURED = 100;
    private static final int GRID = 64;
    private static final int OBSTACLES = 100;
    private static final long SEED = 20261221L;

    private static final AStarBenchmark INSTANCE = new AStarBenchmark();

    private final GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
    private final MovementProfile profile = MovementProfile.builder("bench-agent",
            new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
            .maxHorizontalStep(2.0).maxUpStep(2.0).maxDownStep(2.0).build();
    private final EnvironmentSnapshot snapshot;
    private final GridSpec grid;
    private final Vector3 start = new Vector3(1.5, 0, 1.5);
    private final Vector3 goal = new Vector3(61.5, 0, 61.5);

    private AStarBenchmark() {
        // Deterministic obstacle field: 100 unit cubes inside the grid, avoiding start/goal.
        Random rnd = new Random(SEED);
        List<CollisionObject> objects = new ArrayList<>(OBSTACLES);
        int placed = 0;
        while (placed < OBSTACLES) {
            int x = 4 + rnd.nextInt(GRID - 8);
            int y = 0;
            int z = 4 + rnd.nextInt(GRID - 8);
            double ox = x + rnd.nextDouble() * 0.6, oz = z + rnd.nextDouble() * 0.6;
            if (Math.abs(ox - start.x()) < 3 && Math.abs(oz - start.z()) < 3) continue;
            if (Math.abs(ox - goal.x()) < 3 && Math.abs(oz - goal.z()) < 3) continue;
            objects.add(new CollisionObject(placed + 1,
                    new BoxShape(AABB.of(ox, y, oz, ox + 1, y + 3, oz + 1)), Transform3D.IDENTITY));
            placed++;
        }
        snapshot = new EnvironmentSnapshot(1, objects, AABB.of(0, -4, 0, GRID, 20, GRID));
        grid = GridSpec.uniform(Vector3.ZERO, 1.0, snapshot.worldBounds());
    }

    private PlannerRequest request() {
        return engine.request()
                .start(start).goal(goal).profile(profile).environment(snapshot)
                .grid(grid).algorithm(SearchAlgorithm.ASTAR)
                .budget(SearchBudget.of(60_000_000_000L, 2_000_000, 200_000_000, 2_000_000, 2_000_000))
                .build();
    }

    private record Sample(long nanos, int expanded, int collisions, int frontier, boolean success) {}

    private Sample runOnce() {
        long t0 = System.nanoTime();
        PathResult result = engine.plan(request());
        long dt = System.nanoTime() - t0;
        SearchStatistics stats = result.statistics();
        return new Sample(dt, stats.expandedNodes(), stats.collisionChecks(), stats.frontierPeak(), result.success());
    }

    public static void main(String[] args) throws Exception {
        String outDir = args.length > 0 ? args[0] : "reports/benchmark";
        Files.createDirectories(Path.of(outDir));

        for (int i = 0; i < WARMUP; i++) INSTANCE.runOnce();

        long[] times = new long[MEASURED];
        int[] expanded = new int[MEASURED], collisions = new int[MEASURED], frontier = new int[MEASURED];
        int successes = 0;
        for (int i = 0; i < MEASURED; i++) {
            Sample s = INSTANCE.runOnce();
            times[i] = s.nanos();
            expanded[i] = s.expanded();
            collisions[i] = s.collisions();
            frontier[i] = s.frontier();
            if (s.success()) successes++;
        }

        long[] sorted = times.clone();
        Arrays.sort(sorted);
        double p50 = sorted[(int) (0.50 * (MEASURED - 1))] / 1e6;
        double p95 = sorted[(int) (0.95 * (MEASURED - 1))] / 1e6;
        double max = sorted[MEASURED - 1] / 1e6;
        double avg = Arrays.stream(times).average().orElse(0) / 1e6;

        Runtime rt = Runtime.getRuntime();
        long heapUsedMiB = (rt.totalMemory() - rt.freeMemory()) / (1024 * 1024);
        long heapMaxMiB = rt.maxMemory() / (1024 * 1024);

        String report = String.format(
                "GeoPath3D Benchmark Report%n" +
                "=========================%n" +
                "scenario: %dx%dx%d grid, %d AABB obstacles, A*%n" +
                "warmup: %d, measured: %d, seed: %d%n" +
                "successes: %d/%d%n" +
                "time ms: avg=%.3f p50=%.3f p95=%.3f max=%.3f%n" +
                "expanded nodes (last): %d%n" +
                "collision checks (last): %d%n" +
                "peak OPEN (last): %d%n" +
                "heap used MiB: %d (max %d)%n" +
                "target P95 < 200 ms: %s%n",
                GRID, GRID, GRID, OBSTACLES, WARMUP, MEASURED, SEED,
                successes, MEASURED, avg, p50, p95, max,
                expanded[MEASURED - 1], collisions[MEASURED - 1], frontier[MEASURED - 1],
                heapUsedMiB, heapMaxMiB, p95 < 200 ? "PASS" : "FAIL");

        System.out.print(report);
        Path file = Path.of(outDir, "astar-64-100.txt");
        try (PrintWriter w = new PrintWriter(file.toFile())) { w.print(report); }
        System.out.println("report written to " + file.toAbsolutePath());
    }
}
