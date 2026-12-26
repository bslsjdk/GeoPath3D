package io.geopath3d.benchmark;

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
import io.geopath3d.runtime.CompactSippActionPlanner;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.validation.PathValidator;

import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-35 benchmark: optimized compact dynamic A* and compact SIPP on the same inputs.
 *
 * Scenarios: no entity, static clear, static blocked goal (budget exhaustion / no path),
 * crossing, same direction, two entities, WAIT-required (Phase-27 moving blocker), long window.
 * Each cell: 1 warmup + REPS measured plans, every plan with a fresh checker/planner (same
 * cache lifetime as a runtime request). Reports success, arrival tick, expanded, generated,
 * WAIT transitions, P50/P95/max planning ms, per-plan thread allocation and live heap growth,
 * static path validation and whether the plan contains a real WAIT segment.
 *
 * Usage: java ... Phase35DynamicPlannerBenchmark [outputDir] (default reports/benchmark/phase35)
 * Properties: -Dbench.reps=5 -Dbench.maxExp=6000
 */
public final class Phase35DynamicPlannerBenchmark {
    private static final int REPS = Integer.getInteger("bench.reps", 5);
    private static final int WARMUP = Integer.getInteger("bench.warmup", 1);
    private static final int MAX_EXP = Integer.getInteger("bench.maxExp", 6000);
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

    private static EnvironmentSnapshot arena() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -6; x <= 6; x++)
            for (int z = -6; z <= 6; z++) {
                objs.add(new CollisionObject(1000L + (x + 20) * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-6, 63, -6, 7, 71, 7), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot floor() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -2; x <= 10; x++)
            for (int z = -2; z <= 10; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -2, 11, 71, 11), new SurfacePropertyMap(surf));
    }

    private static DynamicObstacle obs(long id, double x, double y, double z,
                                       double vx, double vy, double vz, double err, double validTo) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(x, y, z)), new Vector3(vx, vy, vz), 0, validTo, err);
    }

    private record Scenario(String name, EnvironmentSnapshot snap, Vector3 goal,
                            List<DynamicObstacle> obstacles, long window, String note) {}

    private record Cell(String scenario, String algorithm, boolean ok, long arrival, int expanded,
                        int generated, int waitTransitions, double p50, double p95, double max,
                        double allocMb, double liveHeapMb, boolean pathValid, boolean hasWait, String reason) {}

    private static Cell measure(Scenario sc, boolean sipp) throws Exception {
        long[] times = new long[REPS];
        long allocSum = 0, liveSum = 0;
        boolean ok = false, pathValid = false, hasWait = false;
        long arrival = -1;
        int expanded = 0, generated = 0, waitT = 0;
        String reason = "";
        Vector3 start = new Vector3(0.5, F, 0.5);
        for (int i = -WARMUP; i < REPS; i++) {
            var profile = MinecraftPlayerProfiles.fromState(
                    PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                    P, new SnapshotMotionQuery(sc.snap()), true);
            var checker = new ActionMotionChecker(new CollisionWorld(sc.snap()), profile, true);
            System.gc();
            Thread.sleep(30);
            long before = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
            long a0 = allocated();
            long t0 = System.nanoTime();
            if (sipp) {
                var p = new CompactSippActionPlanner(checker, profile, sc.snap(),
                        new CompactSippActionPlanner.Config(MAX_EXP, 60, 5, 0.2));
                var r = p.plan(start, sc.goal(), 0, sc.obstacles(), sc.window());
                ok = r.success();
                arrival = r.arrivalTick();
                expanded = r.expanded();
                generated = r.generated();
                waitT = r.waitTransitions();
                reason = r.reason() == null ? "" : r.reason();
                if (ok) {
                    pathValid = new PathValidator(new CollisionWorld(sc.snap())).validate(r.path()).valid();
                    hasWait = r.path().segments().stream()
                            .anyMatch(s -> s.hasAction() && s.action().kind() == ActionKind.WAIT);
                }
            } else {
                var p = new CompactTemporalActionPlanner(checker, profile, sc.snap(),
                        new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                                MAX_EXP, 60, 5, 0.2, true));
                var r = p.plan(start, sc.goal(), 0, sc.obstacles(), sc.window());
                ok = r.success();
                arrival = r.arrivalTick();
                expanded = r.stats().expanded();
                generated = r.stats().generated();
                waitT = r.stats().waitTransitions();
                reason = r.reason() == null ? "" : r.reason();
                if (ok) {
                    pathValid = new PathValidator(new CollisionWorld(sc.snap())).validate(r.path()).valid();
                    hasWait = r.path().segments().stream()
                            .anyMatch(s -> s.hasAction() && s.action().kind() == ActionKind.WAIT);
                }
            }
            long elapsed = (System.nanoTime() - t0) / 1_000_000;
            if (i >= 0) {
                times[i] = elapsed;
                allocSum += allocated() - a0;
                long after = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
                liveSum += Math.max(0, after - before);
            }
        }
        return new Cell(sc.name(), sipp ? "SIPP" : "ASTAR", ok, arrival, expanded, generated, waitT,
                pct(times, 0.5), pct(times, 0.95), Arrays.stream(times).max().orElse(0),
                allocSum / (double) REPS / 1e6, liveSum / (double) REPS / 1e6,
                pathValid, hasWait, reason);
    }

    private static String esc(String s) {
        return s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ");
    }

    public static void main(String[] args) throws Exception {
        Path outDir = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase35");
        Files.createDirectories(outDir);
        List<Scenario> scenarios = new ArrayList<>();
        scenarios.add(new Scenario("no_entity", arena(), new Vector3(5.0, F, 0.5), List.of(), 900, "open arena, no dynamic entity"));
        scenarios.add(new Scenario("static_clear", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 2.5, F, 2.5, 0, 0, 0, 0.02, 900)), 900, "static entity off the route"));
        scenarios.add(new Scenario("static_blocked", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 4.5, F, 0.5, 0, 0, 0, 0.02, 900)), 900, "static entity covers the goal cell; no path within budget"));
        scenarios.add(new Scenario("crossing", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 2.5, F, -1.0, 0, 0, 0.04, 0.01, 900)), 900, "entity crosses the corridor"));
        scenarios.add(new Scenario("same_direction", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 3.5, F, 0.5, 0.04, 0, 0, 0.01, 900)), 900, "entity moves ahead of the player"));
        scenarios.add(new Scenario("two_entities", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 2.5, F, -1.0, 0, 0, 0.04, 0.01, 900),
                        obs(2, 4.0, F, 1.5, 0, 0, -0.04, 0.01, 900)), 900, "two crossing entities"));
        scenarios.add(new Scenario("wait_needed", floor(), new Vector3(4.5, F, 0.5),
                List.of(obs(1, 3.0, F, 9.3, 0, 0, -0.22, 0.0, 80)), 300,
                "Phase-27 moving blocker: the corridor is blocked when the player arrives"));
        scenarios.add(new Scenario("long_window", arena(), new Vector3(5.0, F, 0.5),
                List.of(obs(1, 2.5, F, -1.0, 0, 0, 0.02, 0.01, 3000)), 3000, "3000-tick prediction window"));

        List<Cell> cells = new ArrayList<>();
        for (Scenario sc : scenarios) {
            System.out.println("=== " + sc.name() + " (" + sc.note() + ", reps=" + REPS + ") ===");
            Cell a = measure(sc, false);
            Cell s = measure(sc, true);
            cells.add(a);
            cells.add(s);
            for (Cell c : new Cell[]{a, s}) {
                System.out.printf("%-15s %-5s ok=%-5s arrival=%-4d expanded=%-5d generated=%-6d waitT=%-5d "
                                + "P50=%.0fms P95=%.0fms max=%.0fms alloc=%.0fMB live=%.0fMB pathValid=%-5s hasWait=%-5s%n",
                        c.scenario(), c.algorithm(), c.ok(), c.arrival(), c.expanded(), c.generated(),
                        c.waitTransitions(), c.p50(), c.p95(), c.max(), c.allocMb(), c.liveHeapMb(),
                        c.pathValid(), c.hasWait());
            }
        }

        StringBuilder json = new StringBuilder("[\n");
        for (int i = 0; i < cells.size(); i++) {
            Cell c = cells.get(i);
            json.append("  {\"scenario\":\"").append(esc(c.scenario()))
                    .append("\",\"algorithm\":\"").append(c.algorithm())
                    .append("\",\"ok\":").append(c.ok())
                    .append(",\"arrivalTick\":").append(c.arrival())
                    .append(",\"expanded\":").append(c.expanded())
                    .append(",\"generated\":").append(c.generated())
                    .append(",\"waitTransitions\":").append(c.waitTransitions())
                    .append(",\"p50Ms\":").append(String.format(java.util.Locale.ROOT, "%.2f", c.p50()))
                    .append(",\"p95Ms\":").append(String.format(java.util.Locale.ROOT, "%.2f", c.p95()))
                    .append(",\"maxMs\":").append(String.format(java.util.Locale.ROOT, "%.2f", c.max()))
                    .append(",\"allocMbPerPlan\":").append(String.format(java.util.Locale.ROOT, "%.2f", c.allocMb()))
                    .append(",\"liveHeapMb\":").append(String.format(java.util.Locale.ROOT, "%.2f", c.liveHeapMb()))
                    .append(",\"pathValid\":").append(c.pathValid())
                    .append(",\"hasWait\":").append(c.hasWait())
                    .append(",\"reason\":\"").append(esc(c.reason())).append("\"}");
            json.append(i + 1 < cells.size() ? ",\n" : "\n");
        }
        json.append("]\n");
        Files.writeString(outDir.resolve("results.json"), json.toString());

        StringBuilder md = new StringBuilder();
        md.append("# Phase 35 dynamic planner benchmark\n\n");
        md.append("Environment: ").append(System.getProperty("os.name")).append(' ')
                .append(System.getProperty("os.arch")).append(", JDK ")
                .append(System.getProperty("java.version")).append(", reps=").append(REPS)
                .append(", maxExpansions=").append(MAX_EXP).append("\n\n");
        md.append("| scenario | algorithm | ok | arrival | expanded | generated | WAIT | P50 ms | P95 ms | max ms | alloc MB/plan | live heap MB | path valid | has WAIT |\n");
        md.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
        for (Cell c : cells) {
            md.append("| ").append(c.scenario()).append(" | ").append(c.algorithm())
                    .append(" | ").append(c.ok()).append(" | ").append(c.arrival())
                    .append(" | ").append(c.expanded()).append(" | ").append(c.generated())
                    .append(" | ").append(c.waitTransitions())
                    .append(" | ").append(String.format(java.util.Locale.ROOT, "%.0f", c.p50()))
                    .append(" | ").append(String.format(java.util.Locale.ROOT, "%.0f", c.p95()))
                    .append(" | ").append(String.format(java.util.Locale.ROOT, "%.0f", c.max()))
                    .append(" | ").append(String.format(java.util.Locale.ROOT, "%.0f", c.allocMb()))
                    .append(" | ").append(String.format(java.util.Locale.ROOT, "%.0f", c.liveHeapMb()))
                    .append(" | ").append(c.pathValid()).append(" | ").append(c.hasWait()).append(" |\n");
        }
        Files.writeString(outDir.resolve("summary.md"), md.toString());
        System.out.println("wrote " + outDir.resolve("results.json") + " and " + outDir.resolve("summary.md"));
    }
}
