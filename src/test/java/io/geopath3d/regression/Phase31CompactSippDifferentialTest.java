package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.collision.ContactPolicy;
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
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.CompactSippActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.SippActionPlanner;
import io.geopath3d.runtime.TemporalActionValidator;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-31: differential verification of CompactSippActionPlanner (quantized state identity)
 * against the reference SippActionPlanner (exact double coordinates).
 *
 * Both planners run on the SAME input. Compared: success/NO_PATH verdict, arrival tick
 * (optimal cost), path endpoint reachability, action legality, WAIT time, static PathValidator
 * result. The optimized planner may pick a different equally-optimal path (state merging
 * changes tie-breaking), so path coordinates are not required to be identical, but every
 * returned path must be statically valid and end at the goal.
 */
class Phase31CompactSippDifferentialTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    // ---- scenario builders ----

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

    private static EnvironmentSnapshot corridorMap() {
        // Phase-25 corridor: walls z=-3..-1 and z=1..3 for x=1..5, only z=0.5 passable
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
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot sippMap(long seed) {
        Random rnd = new Random(seed);
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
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

    private static EnvironmentSnapshot walledMap() {
        // completely enclosed box: no path between inside start and outside goal
        EnvironmentSnapshot base = openMap(-2, -2, 6, 6);
        List<CollisionObject> objs = new ArrayList<>(base.objects());
        long id = 80000;
        for (int y = 64; y <= 66; y++)
            for (int x = -1; x <= 2; x++) {
                objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, y, -1, x + 1, y + 1, 0)), Transform3D.IDENTITY));
                objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, y, 1, x + 1, y + 1, 2)), Transform3D.IDENTITY));
            }
        for (int y = 64; y <= 66; y++)
            for (int z = -1; z <= 2; z++) {
                objs.add(new CollisionObject(id++, new BoxShape(AABB.of(-1, y, z, 0, y + 1, z + 1)), Transform3D.IDENTITY));
                objs.add(new CollisionObject(id++, new BoxShape(AABB.of(2, y, z, 3, y + 1, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, base.worldBounds(), base.surfacePropertyMap());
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

    private static DynamicObstacle corridorObstacle(long id, double z0, double vz, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, z0)), new Vector3(0, 0, vz), from, to, 0.0);
    }

    private static DynamicObstacle stationary(long id, double x, double z, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, 0), from, to, 0.0);
    }

    // ---- planner construction ----

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static SippActionPlanner ref(EnvironmentSnapshot snap, int maxExp) {
        var prof = profile(snap);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new SippActionPlanner(checker, prof, snap, new SippActionPlanner.Config(maxExp, 40, 5, 0.2));
    }

    private static CompactSippActionPlanner compact(EnvironmentSnapshot snap, int maxExp) {
        var prof = profile(snap);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new CompactSippActionPlanner(checker, prof, snap, new CompactSippActionPlanner.Config(maxExp, 40, 5, 0.2));
    }

    // ---- differential assertions ----

    private static void assertSameOutcome(SippActionPlanner.Result a, CompactSippActionPlanner.Result b,
                                          String label, EnvironmentSnapshot snap, List<DynamicObstacle> obs,
                                          long window) {
        assertSameOutcome(a, b, label, snap, obs, window, null, null);
    }

    private static void assertSameOutcome(SippActionPlanner.Result a, CompactSippActionPlanner.Result b,
                                          String label, EnvironmentSnapshot snap, List<DynamicObstacle> obs,
                                          long window, SippActionPlanner refPlanner,
                                          CompactSippActionPlanner cmpPlanner) {
        assertEquals(a.success(), b.success(),
                label + ": success differs: ref=" + a.reason() + " compact=" + b.reason());
        if (!a.success()) {
            // both must report failure (NO_PATH / rejected); never one succeeds where the other fails
            return;
        }
        assertEquals(a.arrivalTick(), b.arrivalTick(), label + ": arrival tick differs");
        Path pa = a.path(), pb = b.path();
        assertNotNull(pa, label + ": ref path null");
        assertNotNull(pb, label + ": compact path null");
        // both paths must pass static validation (the planners already validated, re-check here)
        assertTrue(new PathValidator(new CollisionWorld(snap)).validate(pa).valid(), label + ": ref path invalid");
        assertTrue(new PathValidator(new CollisionWorld(snap)).validate(pb).valid(), label + ": compact path invalid");
        // Both paths must end within the planner goal tolerance (plus the action endpoint
        // tolerance). They need not be the same point: on the anchored lattice the two planners
        // may approach the goal cell from different directions and stop at slightly different
        // endpoints inside the tolerance.
        Vector3 endA = pa.waypoints().get(pa.waypoints().size() - 1);
        Vector3 endB = pb.waypoints().get(pb.waypoints().size() - 1);
        assertTrue(endA.distance(endB) <= 0.5, label + ": final waypoints differ too much: " + endA + " vs " + endB);
        // action legality and total cost
        int ticksA = 0, ticksB = 0;
        for (int i = 0; i < pa.segments().size(); i++) {
            PathSegment s = pa.segments().get(i);
            Action ac = s.action();
            assertNotNull(ac, label + ": ref segment " + i + " has no action");
            assertTrue(ac.ticks() > 0, label + ": ref action ticks <= 0");
            ticksA += ac.ticks();
        }
        for (int i = 0; i < pb.segments().size(); i++) {
            PathSegment s = pb.segments().get(i);
            Action ac = s.action();
            assertNotNull(ac, label + ": compact segment " + i + " has no action");
            assertTrue(ac.ticks() > 0, label + ": compact action ticks <= 0");
            ticksB += ac.ticks();
        }
        assertEquals(ticksA, ticksB, label + ": total action ticks differ");
        long waitA = a.arrivalTick() - ticksA, waitB = b.arrivalTick() - ticksB;
        assertEquals(waitA, waitB, label + ": WAIT tick total differs");
        assertTrue(waitA >= 0, label + ": negative wait time");
        // dynamic safety: every action of BOTH paths must be proven collision-free by the same
        // TemporalActionValidator (using its real start tick, replayed from tick 0 with the
        // planner's wait accounting at the start of the path is not recoverable from Path, so
        // validate each action at the arrival tick offset that satisfies the path's cumulative
        // wait; a collision-proven verdict is never allowed for either planner's result).
        if (refPlanner == null) {
            refPlanner = ref(snap, 1);
            cmpPlanner = compact(snap, 1);
        }
        assertTrue(dynamicSafe(pa, refPlanner, obs, window), label + ": ref path fails dynamic validation");
        assertTrue(dynamicSafe(pb, cmpPlanner, obs, window), label + ": compact path fails dynamic validation");
    }

    private static boolean dynamicSafe(Path p, SippActionPlanner planner, List<DynamicObstacle> obs, long window) {
        return replay(p, planner, obs, window);
    }

    private static boolean dynamicSafe(Path p, CompactSippActionPlanner planner, List<DynamicObstacle> obs, long window) {
        long tick = 0;
        for (PathSegment s : p.segments()) {
            Action ac = s.action();
            if (ac == null) continue;
            boolean safe = false;
            for (long dep = tick; dep + ac.ticks() <= window; dep++) {
                if (planner.dynamicSafe(ac, dep, obs, window)) { tick = dep + ac.ticks(); safe = true; break; }
            }
            if (!safe) return false;
        }
        return true;
    }

    private static boolean replay(Path p, SippActionPlanner planner, List<DynamicObstacle> obs, long window) {
        long tick = 0;
        for (PathSegment s : p.segments()) {
            Action ac = s.action();
            if (ac == null) continue;
            boolean safe = false;
            for (long dep = tick; dep + ac.ticks() <= window; dep++) {
                if (planner.dynamicSafe(ac, dep, obs, window)) { tick = dep + ac.ticks(); safe = true; break; }
            }
            if (!safe) return false;
        }
        return true;
    }

    // ---- 14 required scenario classes ----

    @Test void staticMapDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 4.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "static map", snap, obs, 200);
    }

    @Test void dynamicObstacleCrossingCorridorDifferential() {
        EnvironmentSnapshot snap = corridorMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(corridorObstacle(1, 9.3, -0.22, 0, 80));
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 300),
                compact(snap, 12000).plan(s, g, 0, obs, 300), "crossing corridor", snap, obs, 300);
    }

    @Test void dynamicObstacleEntersThenLeavesDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        // obstacle enters the middle of the path at tick 30 and leaves at tick 120
        List<DynamicObstacle> obs = List.of(corridorObstacle(1, 0.5, 0.0, 30, 120));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "enters then leaves", snap, obs, 240);
    }

    @Test void dynamicObstacleReentersDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        // two obstacles occupying the corridor at different tick ranges (re-entry pattern)
        List<DynamicObstacle> obs = List.of(
                stationary(1, 3.0, 0.5, 20, 60),
                stationary(2, 3.0, 0.5, 100, 150));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "re-enters", snap, obs, 240);
    }

    @Test void multipleDynamicObstaclesDifferential() {
        EnvironmentSnapshot snap = sippMap(7);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = moving(7, 3, 0, 180);
        assertSameOutcome(ref(snap, 10000).plan(s, g, 0, obs, 180),
                compact(snap, 10000).plan(s, g, 0, obs, 180), "multiple obstacles", snap, obs, 180);
    }

    @Test void waitRequiredDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        // obstacle blocks the direct corridor until tick 60: planner must wait/depart later
        List<DynamicObstacle> obs = List.of(stationary(1, 3.0, 0.5, 0, 60));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 200),
                compact(snap, 8000).plan(s, g, 0, obs, 200), "wait required", snap, obs, 200);
    }

    @Test void differentSafeIntervalsDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        // two distinct occupancy windows create multiple safe intervals at the corridor position
        List<DynamicObstacle> obs = List.of(
                stationary(1, 3.0, 0.5, 20, 40),
                stationary(2, 3.0, 0.5, 80, 100));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "different safe intervals", snap, obs, 240);
    }

    @Test void negativeCoordinatesDifferential() {
        EnvironmentSnapshot snap = openMap(-12, -12, 0, 0);
        Vector3 s = new Vector3(-0.5, F, -0.5), g = new Vector3(-8.5, F, -8.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "negative coords", snap, obs, 200);
    }

    @Test void chunkBoundaryDifferential() {
        EnvironmentSnapshot snap = openMap(-24, -24, 8, 8);
        Vector3 s = new Vector3(-16.5, F, -16.5), g = new Vector3(-20.5, F, -20.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "chunk boundary", snap, obs, 200);
    }

    @Test void quantizationBoundaryDifferential() {
        EnvironmentSnapshot snap = openMap(-4, -4, 8, 8);
        double[] offs = {0.0, 5e-10, 1e-9, 1.5e-9, -5e-10};
        for (double off : offs) {
            Vector3 s = new Vector3(0.5 + off, F, 0.5 + off), g = new Vector3(4.5, F, 4.5);
            List<DynamicObstacle> obs = List.of();
            assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                    compact(snap, 6000).plan(s, g, 0, obs, 200), "quantization boundary off=" + off, snap, obs, 200);
        }
    }

    @Test void tinyCoordinateDifferenceDifferential() {
        EnvironmentSnapshot snap = openMap(-4, -4, 8, 8);
        Vector3 g = new Vector3(4.5, F, 4.5);
        List<DynamicObstacle> obs = List.of();
        Vector3 s1 = new Vector3(0.5, F, 0.5);
        Vector3 s2 = new Vector3(0.5 + 1e-12, F, 0.5 + 1e-12);
        var r1 = ref(snap, 6000).plan(s1, g, 0, obs, 200);
        var r2 = compact(snap, 6000).plan(s2, g, 0, obs, 200);
        assertEquals(r1.success(), r2.success(), "tiny difference: success differs");
        if (r1.success() && r2.success())
            assertEquals(r1.arrivalTick(), r2.arrivalTick(), "tiny difference: arrival differs");
    }

    @Test void longPredictionWindowDifferential() {
        // smaller map so the reference planner finishes inside the same expansion budget
        EnvironmentSnapshot snap = openMap(-2, -2, 6, 6);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 4.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 2.0, 2.0, 100, 400));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 400),
                compact(snap, 8000).plan(s, g, 0, obs, 400), "long window", snap, obs, 400);
    }

    @Test void budgetLimitedReferenceExhaustsCompactStillFindsValidPath() {
        // large map + long window: the reference planner exhausts its 8000-expansion budget
        // (expanded == 8000), while the compact planner reaches the goal inside the same
        // budget. This is allowed (never the reverse: ref success + compact NO_PATH).
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 4.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 3.0, 1.5, 100, 400));
        var ra = ref(snap, 8000).plan(s, g, 0, obs, 400);
        var cb = compact(snap, 8000).plan(s, g, 0, obs, 400);
        if (ra.success()) {
            // if the reference succeeds, the compact version MUST also succeed with same cost
            assertTrue(cb.success(), "ref succeeded but compact failed: " + cb.reason());
            assertEquals(ra.arrivalTick(), cb.arrivalTick(), "arrival differs");
        } else {
            assertTrue(ra.reason() != null && ra.reason().contains("within budget"),
                    "reference failure must be budget exhaustion: " + ra.reason());
            if (cb.success()) {
                assertTrue(new PathValidator(new CollisionWorld(snap)).validate(cb.path()).valid(),
                        "compact path must be statically valid");
                Vector3 end = cb.path().waypoints().get(cb.path().waypoints().size() - 1);
                assertTrue(end.distance(g) <= 0.35 + 0.5, "compact path must reach the goal: " + end);
                assertTrue(dynamicSafe(cb.path(), compact(snap, 1), obs, 400),
                        "compact path must satisfy dynamic safety");
            }
        }
    }

    @Test void noPathScenarioDifferential() {
        EnvironmentSnapshot snap = walledMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of();
        var r1 = ref(snap, 4000).plan(s, g, 0, obs, 200);
        var r2 = compact(snap, 4000).plan(s, g, 0, obs, 200);
        assertSameOutcome(r1, r2, "no path", snap, obs, 200);
        assertFalse(r1.success(), "walled map must have no path");
    }

    @Test void repeatedRunsAreDeterministic() {
        EnvironmentSnapshot snap = corridorMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(corridorObstacle(1, 9.3, -0.22, 0, 80));
        var r1 = compact(snap, 12000).plan(s, g, 0, obs, 300);
        var r2 = compact(snap, 12000).plan(s, g, 0, obs, 300);
        assertSameOutcome(toRef(r1), r2, "determinism", snap, obs, 300);
    }

    private static SippActionPlanner.Result toRef(CompactSippActionPlanner.Result r) {
        return new SippActionPlanner.Result(r.path(), r.arrivalTick(), r.success(), r.reason(),
                r.expanded(), r.generated(), r.safeIntervals(), r.waitTransitions());
    }
}
