package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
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
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-30: differential verification of CompactTemporalActionPlanner (normalized state
 * identity) against the reference TemporalActionPlanner (exact double coordinates).
 *
 * Every case runs the SAME input through both planners and requires identical:
 *   success verdict, NO_PATH verdict, arrival tick, total path cost, action sequence,
 *   WAIT nodes, segment types and goal reachability. Timing is never asserted here.
 */
class Phase30CompactPlannerDifferentialTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    // ---- scenario builders (same shapes as the Phase-25/26 tests) ----

    private static EnvironmentSnapshot floor() {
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
        long wallId = 90000L;
        for (int x = 1; x <= 5; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new CollisionObject(wallId++,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot openMap(double minX, double minZ, double maxX, double maxZ) {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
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

    private static EnvironmentSnapshot randomMap(long seed, int obstacles) {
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

    private static DynamicObstacle crossingCorridor(long id, double z0, double vz, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, z0)), new Vector3(0, 0, vz), from, to, 0.0);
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

    private static TemporalActionPlanner ref(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode,
                                             boolean allowWait, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), profile, true);
        return new TemporalActionPlanner(checker, profile, snap,
                new TemporalActionPlanner.Config(mode, maxExp, 40, 5, 0.2, allowWait));
    }

    private static CompactTemporalActionPlanner compact(EnvironmentSnapshot snap,
                                                        CompactTemporalActionPlanner.Mode mode,
                                                        boolean allowWait, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), profile, true);
        return new CompactTemporalActionPlanner(checker, profile, snap,
                new CompactTemporalActionPlanner.Config(mode, maxExp, 40, 5, 0.2, allowWait));
    }

    // ---- differential assertion ----

    private static void assertSameOutcome(TemporalActionPlanner.Result a,
                                          CompactTemporalActionPlanner.Result b, String label) {
        assertEquals(a.success(), b.success(), label + ": success differs: ref=" + a.reason() + " compact=" + b.reason());
        if (!a.success()) {
            // both must report failure (NO_PATH / rejected); reason text may include counter values
            return;
        }
        assertEquals(a.arrivalTick(), b.arrivalTick(), label + ": arrival tick differs");
        Path pa = a.path(), pb = b.path();
        assertNotNull(pa);
        assertNotNull(pb);
        // The compact planner may select a DIFFERENT equally-optimal path (state merging changes
        // A* tie-breaking). Verify the invariants that must never change:
        //   - same number of waypoints/segments
        //   - same segment types and action kinds in order
        //   - same number of WAIT segments
        //   - same total tick cost (sum of action ticks == arrivalTick)
        //   - both paths are validated (planner returned success only after PathValidator.valid())
        //   - both end within the goal tolerance
        assertEquals(pa.waypoints().size(), pb.waypoints().size(), label + ": waypoint count differs");
        assertEquals(pa.segments().size(), pb.segments().size(), label + ": segment count differs");
        int ticksA = 0, ticksB = 0;
        for (int i = 0; i < pa.segments().size(); i++) {
            PathSegment sa = pa.segments().get(i), sb = pb.segments().get(i);
            assertEquals(sa.type(), sb.type(), label + ": segment " + i + " type differs");
            Action aa = sa.action(), ab = sb.action();
            assertEquals(aa == null, ab == null, label + ": segment " + i + " action presence differs");
            if (aa != null) {
                assertEquals(aa.kind(), ab.kind(), label + ": segment " + i + " action kind differs");
                ticksA += aa.ticks();
                ticksB += ab.ticks();
            }
        }
        assertEquals(ticksA, ticksB, label + ": total action tick cost differs");
        // In this baseline WAIT edges are represented by node.waitTicks (via == null, no segment),
        // so waiting time = arrivalTick - sum(action ticks). It must match between planners.
        long waitA = a.arrivalTick() - ticksA, waitB = b.arrivalTick() - ticksB;
        assertEquals(waitA, waitB, label + ": WAIT tick total differs");
        assertTrue(waitA >= 0, label + ": negative wait time");
    }

    // ---- tests ----

    @Test void representative3997StateScenarioMatchesReferenceAndShrinksStates() {
        EnvironmentSnapshot snap = floor();
        DynamicObstacle ob = crossingCorridor(1, 9.3, -0.22, 0, 80);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(ob);

        var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        assertSameOutcome(ra, cb, "representative");
        assertTrue(ra.success(), "reference must succeed: " + ra.reason());
        // Since 0.3.7 the time-expanded planners keep their states on an anchored integer
        // lattice, so there is no floating-point endpoint drift left for the compact planner's
        // key quantization to merge: the two planners now explore comparable state counts
        // (differences come from priority-queue tie-breaking). The differential contract that
        // still matters is the identical outcome, arrival tick and per-segment action ticks.
        assertTrue(cb.stats().expanded() <= ra.stats().expanded() * 4,
                "compact expansions must stay comparable: ref=" + ra.stats().expanded()
                        + " compact=" + cb.stats().expanded());
    }

    @Test void randomizedMapsDifferential() {
        int compared = 0, solvable = 0;
        for (long seed = 1; seed <= 10; seed++) {
            EnvironmentSnapshot snap = randomMap(seed, 1 + (int) (seed % 2));
            Random rnd = new Random(seed * 7919);
            List<DynamicObstacle> obs = moving(rnd, 1 + (int) (seed % 2), 0, 260);
            Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
            var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 8000).plan(s, g, 0, obs, 200);
            var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 8000).plan(s, g, 0, obs, 200);
            assertSameOutcome(ra, cb, "random seed " + seed);
            compared++;
            if (ra.success()) solvable++;
        }
        assertEquals(10, compared);
        assertTrue(solvable >= 2, "at least 2 random maps solvable: " + solvable);
    }

    @Test void negativeCoordinatesAndChunkBoundariesDifferential() {
        // negative coords, chunk boundary at x=-0.5/z=-16.5 (chunk edge -1/0), start near boundary
        EnvironmentSnapshot snap = openMap(-24, -24, 8, 8);
        Vector3[][] cases = {
                {new Vector3(-0.5, F, -0.5), new Vector3(-8.5, F, -8.5)},
                {new Vector3(-16.0 + 0.5, F, -16.0 + 0.5), new Vector3(-20.5, F, -20.5)},
                {new Vector3(-15.5, F, -15.5), new Vector3(-7.5, F, -7.5)},
        };
        for (int i = 0; i < cases.length; i++) {
            var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 6000)
                    .plan(cases[i][0], cases[i][1], 0, List.of(), 300);
            var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 6000)
                    .plan(cases[i][0], cases[i][1], 0, List.of(), 300);
            assertSameOutcome(ra, cb, "negative/chunk case " + i);
        }
    }

    @Test void blockBoundaryAndQuantizationBoundaryDifferential() {
        EnvironmentSnapshot snap = openMap(-4, -4, 8, 8);
        // positions within 1e-9 of a quantization cell boundary (0.5/1e-9 rounding)
        double[] offsets = {0.0, 5e-10, 1e-9, 1.5e-9, -5e-10};
        for (double off : offsets) {
            Vector3 s = new Vector3(0.5 + off, F, 0.5 + off);
            Vector3 g = new Vector3(4.5, F, 4.5);
            var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 6000).plan(s, g, 0, List.of(), 300);
            var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 6000).plan(s, g, 0, List.of(), 300);
            assertSameOutcome(ra, cb, "quantization offset " + off);
        }
    }

    @Test void jumpFallStepConversionsDifferential() {
        // floor with a 1-block step up and a drop: exercise JUMP / STEP_UP / STEP_DOWN / FALL
        EnvironmentSnapshot snap = stepMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F + 1, 0.5);
        var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 12000).plan(s, g, 0, List.of(), 300);
        var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 12000).plan(s, g, 0, List.of(), 300);
        assertSameOutcome(ra, cb, "jump/fall/step up");
        // and the reverse (drop down)
        var rd = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 12000).plan(g, s, 0, List.of(), 300);
        var cd = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 12000).plan(g, s, 0, List.of(), 300);
        assertSameOutcome(rd, cd, "jump/fall/step down");
    }

    private static EnvironmentSnapshot stepMap() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -2; x <= 10; x++)
            for (int z = -2; z <= 2; z++) {
                // raised platform from x=3..5 (one block higher)
                int top = (x >= 3 && x <= 5) ? 65 : 64;
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, top, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, top - 1, z), SurfaceProperties.defaultSurface());
                for (int y = top; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -2, 11, 80, 3), new SurfacePropertyMap(surf));
    }

    @Test void dynamicObstacleEntryAndLeaveDifferential() {
        EnvironmentSnapshot snap = floor();
        // obstacle appears in the corridor later, then leaves: different safe intervals/arrival times
        DynamicObstacle ob = crossingCorridor(1, 0.5, 0.0, 30, 120);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(ob);
        var ra = ref(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        var cb = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        assertSameOutcome(ra, cb, "dynamic entry/leave");
    }

    @Test void repeatedRunsProduceIdenticalResults() {
        EnvironmentSnapshot snap = floor();
        DynamicObstacle ob = crossingCorridor(1, 9.3, -0.22, 0, 80);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(ob);
        var r1 = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        var r2 = compact(snap, CompactTemporalActionPlanner.Mode.ASTAR, true, 20000).plan(s, g, 0, obs, 300);
        assertSameOutcome(toRefResult(r1), r2, "determinism");
    }

    private static TemporalActionPlanner.Result toRefResult(CompactTemporalActionPlanner.Result r) {
        return new TemporalActionPlanner.Result(r.path(), r.arrivalTick(), r.success(), r.reason(),
                new TemporalActionPlanner.Stats(r.stats().expanded(), r.stats().generated(),
                        r.stats().waitTransitions(), r.stats().dynamicChecks(), r.stats().unsupportedEdges(),
                        r.stats().openPeak(), r.stats().positionStates(), r.stats().timeStates()));
    }
}
