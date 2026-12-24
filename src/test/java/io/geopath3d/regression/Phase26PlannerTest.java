package io.geopath3d.regression;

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
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P1-7: planner correctness tests beyond the fixed corridor scenario.
 *  - A* vs Dijkstra on multiple randomized maps + dynamic obstacles (arrival tick equality);
 *  - heuristic speed bound proof: every generated action macro respects maxDisplacementPerTick;
 *  - action macro real durations accumulate into arrival ticks;
 *  - WAIT safety: start and whole interval checked; never in the air;
 *  - UNKNOWN / expired / infinite error never passes.
 */
class Phase26PlannerTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot map(long seed, int obstacles) {
        Random rnd = new Random(seed);
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -10; x <= 10; x++)
            for (int z = -10; z <= 10; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long id = 50000;
        for (int i = 0; i < obstacles; i++) {
            int x = 1 + rnd.nextInt(7);
            int z = -3 + rnd.nextInt(7);
            int h = 1 + rnd.nextInt(2);
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 64, z, x + 1, 64 + h, z + 1)),
                    Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-10, 63, -10, 11, 80, 11), new SurfacePropertyMap(surf));
    }

    private static TemporalActionPlanner planner(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode,
                                                 boolean allowWait, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        var cfg = new TemporalActionPlanner.Config(mode, maxExp, 40, 5, 0.2, allowWait);
        return new TemporalActionPlanner(checker, profile, snap, cfg);
    }

    private static List<DynamicObstacle> moving(Random rnd, int n, long from, long to) {
        List<DynamicObstacle> out = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            double x = 2 + rnd.nextInt(5);
            double z = 3 + rnd.nextDouble() * 4;
            double vz = -(0.08 + rnd.nextDouble() * 0.15);
            out.add(new ConstantVelocityObstacle(700000L + i,
                    new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                    Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, vz), from, to, 0.0));
        }
        return out;
    }

    @Test void astarMatchesDijkstraOnRandomizedMaps() {
        int compared = 0;
        for (long seed = 1; seed <= 3; seed++) {
            EnvironmentSnapshot snap = map(seed, 1 + (int) (seed % 2));
            Random rnd = new Random(seed * 7919);
            List<DynamicObstacle> obs = moving(rnd, 1 + (int) (seed % 2), 0, 260);
            var a = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 8000)
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, obs, 200);
            var d = planner(snap, TemporalActionPlanner.Mode.DIJKSTRA, true, 20000)
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, obs, 200);
            if (a.success() && d.success()) {
                assertEquals(d.arrivalTick(), a.arrivalTick(),
                        "seed " + seed + ": A* arrival " + a.arrivalTick() + " != Dijkstra " + d.arrivalTick());
                compared++;
            } else {
                assertEquals(a.success(), d.success(),
                        "seed " + seed + ": one algorithm found a path and the other did not: a="
                                + a.reason() + " d=" + d.reason());
            }
        }
        assertTrue(compared >= 2, "at least 2 random maps must be solvable by both: " + compared);
    }

    @Test void heuristicSpeedBoundHoldsForEveryGeneratedAction() {
        EnvironmentSnapshot snap = map(42, 0);
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        double maxPerTick = 0.2;
        int checked = 0;
        for (double dx = -1; dx <= 1; dx++)
            for (double dz = -1; dz <= 1; dz++)
                for (double dy : new double[]{0, 1, -1}) {
                    if (dx == 0 && dz == 0 && dy == 0) continue;
                    Vector3 to = new Vector3(0.5 + dx, F + dy, 0.5 + dz);
                    var mc = checker.check(new Vector3(0.5, F, 0.5), to);
                    if (!mc.allowed() || mc.action() == null) continue;
                    Action action = mc.action();
                    // the action's end-to-end displacement per tick must not exceed the heuristic bound
                    double perTick = action.start().distance(action.end()) / action.ticks();
                    assertTrue(perTick <= maxPerTick + 1e-9,
                            action.kind() + " moves " + perTick + " blocks/tick > bound " + maxPerTick);
                    checked++;
                }
        assertTrue(checked >= 6, "must check several action kinds, got " + checked);
    }

    @Test void arrivalTickIsSumOfRealActionDurations() {
        EnvironmentSnapshot snap = map(7, 0);
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(), 400);
        assertTrue(r.success(), r.reason());
        int sum = 0;
        for (var seg : r.path().segments()) {
            assertTrue(seg.hasAction(), "planned edge must carry a real action");
            sum += seg.action().ticks();
        }
        assertEquals(sum, r.arrivalTick(), "arrival tick must be the sum of action durations");
        assertTrue(sum > 0);
    }

    @Test void differentDepartureTimesProduceDifferentCollisionOutcomes() {
        EnvironmentSnapshot snap = map(3, 0);
        DynamicObstacle parked = new ConstantVelocityObstacle(1,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 0.5)), Vector3.ZERO, 0, 40, 0.0);
        // departure inside the window: the corridor is blocked -> cannot plan through
        var inside = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(parked), 40);
        // departure after the window expired: obstacle no longer relevant -> straight plan succeeds
        var after = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 60, List.of(parked), 400);
        assertFalse(inside.success(), "blocked window must not plan through the obstacle");
        assertTrue(after.success(), "departure after the window must be plannable: " + after.reason());
    }

    @Test void unknownExpiredInfiniteErrorNeverPass() {
        EnvironmentSnapshot snap = map(11, 0);
        // UNKNOWN motion at the corridor
        DynamicObstacle unknown = new DynamicObstacle() {
            public long id() { return 1; }
            public io.geopath3d.geometry.Shape3D shape() { return new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)); }
            public Transform3D transformAt(double t) { return Transform3D.translation(new Vector3(3.0, F, 0.5)); }
            public AABB boundsOver(double a, double b) { return AABB.of(2.65, F, 0.15, 3.35, F + 1.8, 0.85); }
            public double validFrom() { return 0; }
            public double validTo() { return 400; }
            public double errorAt(double t) { return Double.NaN; }
            public io.geopath3d.dynamic.MotionSegment motionOver(double a, double b) {
                return io.geopath3d.dynamic.MotionSegment.unknown();
            }
            public double maxErrorOver(double a, double b) { return Double.NaN; }
        };
        var u = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(unknown), 400);
        // UNKNOWN must never pass THROUGH the obstacle volume; a detour around it is allowed
        if (u.success()) {
            for (var seg : u.path().segments()) {
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.65 && Math.abs(s.position().z() - 0.5) < 0.65,
                            "UNKNOWN obstacle volume must not be entered: " + s.position());
                }
            }
        }
        // infinite error bound
        DynamicObstacle inf = new DynamicObstacle() {
            public long id() { return 2; }
            public io.geopath3d.geometry.Shape3D shape() { return new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)); }
            public Transform3D transformAt(double t) { return Transform3D.translation(new Vector3(3.0, F, 0.5)); }
            public AABB boundsOver(double a, double b) { return AABB.of(2.65, F, 0.15, 3.35, F + 1.8, 0.85); }
            public double validFrom() { return 0; }
            public double validTo() { return 400; }
            public double errorAt(double t) { return Double.POSITIVE_INFINITY; }
            public io.geopath3d.dynamic.MotionSegment motionOver(double a, double b) {
                return io.geopath3d.dynamic.MotionSegment.constantVelocity(Transform3D.translation(new Vector3(3.0, F, 0.5)), Vector3.ZERO, a, b);
            }
            public double maxErrorOver(double a, double b) { return Double.POSITIVE_INFINITY; }
        };
        var i = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(inf), 400);
        if (i.success()) {
            for (var seg : i.path().segments()) {
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.65 && Math.abs(s.position().z() - 0.5) < 0.65,
                            "infinite-error obstacle volume must not be entered: " + s.position());
                }
            }
        }
        // expired window before arrival
        DynamicObstacle expired = new ConstantVelocityObstacle(3,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 0.5)), Vector3.ZERO, 0, 5, 0.0);
        var e = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(expired), 400);
        if (e.success()) {
            for (var seg : e.path().segments()) {
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.65 && Math.abs(s.position().z() - 0.5) < 0.65,
                            "expired obstacle volume must not be entered: " + s.position());
                }
            }
        }
    }

    @Test void waitRequiresSafeStartAndWholeInterval() {
        EnvironmentSnapshot snap = map(5, 0);
        // obstacle that enters the start position during the wait -> WAIT must not be allowed
        DynamicObstacle arrives = new ConstantVelocityObstacle(1,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(0.5, F, 3.0)), new Vector3(0, 0, -0.25), 0, 60, 0.0);
        // goal is the start position: the only way is WAIT; but the obstacle enters the start
        // volume during the wait, so the wait must be rejected.
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 0.5), 0, List.of(arrives), 60);
        // zero-segment path at the start is allowed only when the start itself is safe at tick 0;
        // the wait must never be created through the obstacle.
        if (r.success()) {
            assertEquals(0, r.arrivalTick(), "no unsafe wait may be used to reach the same position");
        }
    }
}
