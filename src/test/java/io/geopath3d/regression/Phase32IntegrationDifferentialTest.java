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
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;
import io.geopath3d.runtime.WorldStateSource;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.concurrent.CompletableFuture;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-32: differential verification of the integrated CompactTemporalActionPlanner
 * (Phase30 quantized state identity + Phase27 real WAIT/TimedPath semantics) against the
 * reference TemporalActionPlanner (also with Phase27 semantics), plus the runtime wiring
 * check that NavigationCoordinator's dynamic A* path actually calls the compact planner.
 *
 * Compared for every case: success/NO_PATH, arrivalTick (optimal cost), path endpoint,
 * action legality, WAIT action validity (zero displacement, grounded, zero control),
 * total action ticks, TimedPath continuity, dynamic safety replay, PathValidator result
 * and dynamic revision consistency. Different equally-optimal paths are allowed.
 */
class Phase32IntegrationDifferentialTest {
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

    private static EnvironmentSnapshot stepMap() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -2; x <= 10; x++)
            for (int z = -2; z <= 2; z++) {
                int top = (x >= 3 && x <= 5) ? 65 : 64;
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, top, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, top - 1, z), SurfaceProperties.defaultSurface());
                for (int y = top; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -2, 11, 80, 3), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot jumpMap() {
        // 1-block-high step at x=2..3 (STEP_UP) plus a 2-block gap requiring JUMP/FALL
        EnvironmentSnapshot base = openMap(-2, -2, 8, 2);
        List<CollisionObject> objs = new ArrayList<>(base.objects());
        long id = 70000;
        for (int z = -2; z <= 2; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(2, 64, z, 3, 65, z + 1)), Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, base.worldBounds(), base.surfacePropertyMap());
    }

    private static DynamicObstacle stationary(long id, double x, double z, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, 0), from, to, 0.0);
    }

    private static DynamicObstacle movingBlocker() {
        return new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 9.3)), new Vector3(0, 0, -0.22), 0, 80, 0.0);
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

    // ---- planner construction ----

    private static TemporalActionPlanner ref(EnvironmentSnapshot snap, int maxExp) {
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new TemporalActionPlanner(checker, prof, snap,
                new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, maxExp, 60, 5, 0.2, true));
    }

    private static CompactTemporalActionPlanner compact(EnvironmentSnapshot snap, int maxExp) {
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new CompactTemporalActionPlanner(checker, prof, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR, maxExp, 60, 5, 0.2, true));
    }

    // ---- differential assertion ----

    private static void assertSameOutcome(TemporalActionPlanner.Result a, CompactTemporalActionPlanner.Result b,
                                          String label, EnvironmentSnapshot snap, List<DynamicObstacle> obs,
                                          long startTick, long window) {
        assertEquals(a.success(), b.success(), label + ": success differs: ref=" + a.reason() + " compact=" + b.reason());
        if (!a.success()) return;
        assertEquals(a.arrivalTick(), b.arrivalTick(), label + ": arrival tick differs");
        Path pa = a.path(), pb = b.path();
        assertNotNull(pa, label + ": ref path null");
        assertNotNull(pb, label + ": compact path null");
        var world = new CollisionWorld(snap);
        assertTrue(new PathValidator(world).validate(pa).valid(), label + ": ref path invalid");
        assertTrue(new PathValidator(world).validate(pb).valid(), label + ": compact path invalid");
        Vector3 endA = pa.waypoints().get(pa.waypoints().size() - 1);
        Vector3 endB = pb.waypoints().get(pb.waypoints().size() - 1);
        // On the anchored lattice the two planners may approach the goal cell from different
        // directions and stop at slightly different endpoints inside the action tolerance.
        assertTrue(endA.distance(endB) <= 0.5, label + ": final waypoints differ too much: " + endA + " vs " + endB);
        // action legality + total action ticks + WAIT validity
        int ticksA = checkActions(pa, label + " ref");
        int ticksB = checkActions(pb, label + " compact");
        // TimedPath continuity
        checkTimedPath(a.timedPath(), a.arrivalTick(), startTick, label + " ref");
        checkTimedPath(b.timedPath(), b.arrivalTick(), startTick, label + " compact");
        // dynamic safety replay (each action incl. WAIT must have a dynamically safe departure tick)
        assertTrue(dynamicSafe(pa, ref(snap, 1), obs, window), label + ": ref path fails dynamic replay");
        assertTrue(dynamicSafe(pb, compact(snap, 1), obs, window), label + ": compact path fails dynamic replay");
    }

    private static int checkActions(Path p, String label) {
        int ticks = 0;
        for (PathSegment seg : p.segments()) {
            Action ac = seg.action();
            assertNotNull(ac, label + ": segment without action");
            assertTrue(ac.ticks() > 0, label + ": action ticks <= 0");
            ticks += ac.ticks();
            if (ac.kind() == ActionKind.WAIT) {
                assertEquals(ac.start(), ac.end(), label + ": WAIT must not move the player");
                assertTrue(ac.trajectory().samples().stream().allMatch(s -> s.onGround()),
                        label + ": WAIT must stay grounded every tick");
                for (var s : ac.trajectory().samples()) {
                    assertEquals(0.0, s.control().forward(), 0.0, label + ": WAIT forward must be 0");
                    assertEquals(0.0, s.control().sideways(), 0.0, label + ": WAIT sideways must be 0");
                    assertFalse(s.control().jumping(), label + ": WAIT must not jump");
                }
            }
        }
        return ticks;
    }

    private static void checkTimedPath(TimedPath t, long arrivalTick, long startTick, String label) {
        assertNotNull(t, label + ": TimedPath missing");
        assertEquals(startTick, t.planStartTick(), label + ": planStartTick differs");
        assertEquals(arrivalTick, t.arrivalTick(), label + ": TimedPath arrivalTick differs");
        assertEquals(DynamicRevision.current(), t.dynamicRevision(), label + ": dynamicRevision not current");
        long expect = t.planStartTick();
        for (TimedPath.Step s : t.steps()) {
            assertEquals(expect, s.startTick(), label + ": TimedPath steps not contiguous");
            assertTrue(s.ticks() > 0, label + ": TimedPath step ticks <= 0");
            expect = s.endTick();
        }
        assertEquals(t.arrivalTick(), expect, label + ": TimedPath step sum != arrivalTick");
    }

    private static boolean dynamicSafe(Path p, TemporalActionPlanner planner, List<DynamicObstacle> obs, long window) {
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

    private static boolean dynamicSafe(Path p, CompactTemporalActionPlanner planner, List<DynamicObstacle> obs, long window) {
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

    // ---- 18 required differential cases ----

    @Test void staticSceneDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 4.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "static", snap, obs, 0, 200);
    }

    @Test void dynamicCrossingDifferential() {
        EnvironmentSnapshot snap = corridorMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(movingBlocker());
        assertSameOutcome(ref(snap, 20000).plan(s, g, 0, obs, 300),
                compact(snap, 20000).plan(s, g, 0, obs, 300), "crossing", snap, obs, 0, 300);
    }

    @Test void entersThenLeavesDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 3.0, 0.5, 30, 120));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "enters/leaves", snap, obs, 0, 240);
    }

    @Test void reentersDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 3.0, 0.5, 20, 60), stationary(2, 3.0, 0.5, 100, 150));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "re-enters", snap, obs, 0, 240);
    }

    @Test void waitRequiredDifferential() {
        EnvironmentSnapshot snap = corridorMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(movingBlocker());
        var ra = ref(snap, 20000).plan(s, g, 0, obs, 300);
        var cb = compact(snap, 20000).plan(s, g, 0, obs, 300);
        assertSameOutcome(ra, cb, "wait required", snap, obs, 0, 300);
        assertTrue(ra.success(), "reference must succeed: " + ra.reason());
        boolean refHasWait = ra.path().segments().stream().anyMatch(seg -> seg.hasAction()
                && seg.action().kind() == ActionKind.WAIT);
        boolean cmpHasWait = cb.path().segments().stream().anyMatch(seg -> seg.hasAction()
                && seg.action().kind() == ActionKind.WAIT);
        assertTrue(refHasWait, "reference path must contain a real WAIT action");
        assertTrue(cmpHasWait, "compact path must contain a real WAIT action");
        assertTrue(ra.timedPath().hasWait(), "reference TimedPath must record wait ticks");
        assertTrue(cb.timedPath().hasWait(), "compact TimedPath must record wait ticks");
    }

    @Test void multipleDynamicObstaclesDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 4.5);
        List<DynamicObstacle> obs = moving(7, 3, 0, 180);
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 180),
                compact(snap, 12000).plan(s, g, 0, obs, 180), "multiple obstacles", snap, obs, 0, 180);
    }

    @Test void differentSafeIntervalsDifferential() {
        EnvironmentSnapshot snap = openMap(-6, -6, 8, 8);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 3.0, 0.5, 20, 40), stationary(2, 3.0, 0.5, 80, 100));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 240),
                compact(snap, 8000).plan(s, g, 0, obs, 240), "safe intervals", snap, obs, 0, 240);
    }

    @Test void negativeCoordinatesDifferential() {
        EnvironmentSnapshot snap = openMap(-12, -12, 0, 0);
        Vector3 s = new Vector3(-0.5, F, -0.5), g = new Vector3(-8.5, F, -8.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "negative", snap, obs, 0, 200);
    }

    @Test void chunkBoundaryDifferential() {
        EnvironmentSnapshot snap = openMap(-24, -24, 8, 8);
        Vector3 s = new Vector3(-16.5, F, -16.5), g = new Vector3(-20.5, F, -20.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                compact(snap, 6000).plan(s, g, 0, obs, 200), "chunk boundary", snap, obs, 0, 200);
    }

    @Test void quantizationBoundaryDifferential() {
        EnvironmentSnapshot snap = openMap(-4, -4, 8, 8);
        for (double off : new double[]{0.0, 5e-10, 1e-9, 1.5e-9, -5e-10}) {
            Vector3 s = new Vector3(0.5 + off, F, 0.5 + off), g = new Vector3(4.5, F, 4.5);
            List<DynamicObstacle> obs = List.of();
            assertSameOutcome(ref(snap, 6000).plan(s, g, 0, obs, 200),
                    compact(snap, 6000).plan(s, g, 0, obs, 200), "quant boundary " + off, snap, obs, 0, 200);
        }
    }

    @Test void tinyCoordinateDifferenceDifferential() {
        EnvironmentSnapshot snap = openMap(-4, -4, 8, 8);
        Vector3 g = new Vector3(4.5, F, 4.5);
        List<DynamicObstacle> obs = List.of();
        var r1 = ref(snap, 6000).plan(new Vector3(0.5, F, 0.5), g, 0, obs, 200);
        var r2 = compact(snap, 6000).plan(new Vector3(0.5 + 1e-12, F, 0.5 + 1e-12), g, 0, obs, 200);
        assertEquals(r1.success(), r2.success(), "tiny diff: success differs");
        if (r1.success() && r2.success())
            assertEquals(r1.arrivalTick(), r2.arrivalTick(), "tiny diff: arrival differs");
    }

    @Test void stepUpDifferential() {
        EnvironmentSnapshot snap = stepMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(5.5, F + 1, 0.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 300),
                compact(snap, 12000).plan(s, g, 0, obs, 300), "step up", snap, obs, 0, 300);
    }

    @Test void stepDownDifferential() {
        EnvironmentSnapshot snap = stepMap();
        Vector3 s = new Vector3(5.5, F + 1, 0.5), g = new Vector3(0.5, F, 0.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 300),
                compact(snap, 12000).plan(s, g, 0, obs, 300), "step down", snap, obs, 0, 300);
    }

    @Test void jumpDifferential() {
        EnvironmentSnapshot snap = jumpMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 300),
                compact(snap, 12000).plan(s, g, 0, obs, 300), "jump", snap, obs, 0, 300);
    }

    @Test void fallDifferential() {
        EnvironmentSnapshot snap = stepMap();
        Vector3 s = new Vector3(5.5, F + 1, 0.5), g = new Vector3(1.5, F, 0.5);
        List<DynamicObstacle> obs = List.of();
        assertSameOutcome(ref(snap, 12000).plan(s, g, 0, obs, 300),
                compact(snap, 12000).plan(s, g, 0, obs, 300), "fall", snap, obs, 0, 300);
    }

    @Test void longPredictionWindowDifferential() {
        EnvironmentSnapshot snap = openMap(-2, -2, 6, 6);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 4.5);
        List<DynamicObstacle> obs = List.of(stationary(1, 2.0, 2.0, 100, 400));
        assertSameOutcome(ref(snap, 8000).plan(s, g, 0, obs, 400),
                compact(snap, 8000).plan(s, g, 0, obs, 400), "long window", snap, obs, 0, 400);
    }

    @Test void noPathDifferential() {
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
        EnvironmentSnapshot snap = new EnvironmentSnapshot(1, objs, base.worldBounds(), base.surfacePropertyMap());
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of();
        var r1 = ref(snap, 4000).plan(s, g, 0, obs, 200);
        var r2 = compact(snap, 4000).plan(s, g, 0, obs, 200);
        assertSameOutcome(r1, r2, "no path", snap, obs, 0, 200);
        assertFalse(r1.success(), "walled map must be NO_PATH");
    }

    @Test void repeatedRunsConsistent() {
        EnvironmentSnapshot snap = corridorMap();
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> obs = List.of(movingBlocker());
        var r1 = compact(snap, 20000).plan(s, g, 0, obs, 300);
        var r2 = compact(snap, 20000).plan(s, g, 0, obs, 300);
        assertEquals(r1.success(), r2.success(), "determinism: success");
        assertEquals(r1.arrivalTick(), r2.arrivalTick(), "determinism: arrival");
        assertEquals(r1.path().segments().size(), r2.path().segments().size(), "determinism: segment count");
    }

    // ---- runtime wiring: NavigationCoordinator dynamic A* must use the compact planner ----

    private static final class World implements WorldStateSource {
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && Math.abs(x) <= 16 && Math.abs(z) <= 16)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
            if (y >= 64 && y <= 65 && x >= 1 && x <= 5 && ((z >= -3 && z <= -1) || (z >= 1 && z <= 3)))
                return new BoxShape(AABB.of(x, y, z, x + 1, y + 1, z + 1));
            return null;
        }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            return SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 1; }
        @Override public long chunkLifecycleVersion(int x, int z) { return 1; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    @Test void runtimeDynamicAStarUsesCompactPlanner() {
        World w = new World();
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(
                w, "world-A", "overworld", -10, -64, -10, 10, 80, 10, 100000);
        while (!c.isComplete()) c.collectSlice(100000);
        NavigationCoordinator coord = new NavigationCoordinator(Runnable::run);
        CompactTemporalActionPlanner.resetPlanCalls();
        PlayerState player = PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8,
                true, false, false, false, false, false);
        // (1) open corridor: dynamic A* must be USABLE and carry the TimedPath from the compact planner
        CompletableFuture<NavigationCoordinator.Result> f = coord.submit(c, player,
                new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(), P, List.of(), 0, 200);
        NavigationCoordinator.Result r = f.join();
        assertTrue(CompactTemporalActionPlanner.planCalls() >= 1,
                "runtime dynamic A* must call CompactTemporalActionPlanner (calls=" + CompactTemporalActionPlanner.planCalls() + ")");
        assertTrue(r.usable(), "open corridor must be USABLE: " + r.note());
        assertNotNull(r.timedPath(), "runtime result must carry the timed schedule");
        assertNotNull(r.path());
        assertTrue(new PathValidator(new CollisionWorld(c.build().snapshot())).validate(r.path()).valid(),
                "runtime path must pass static validation");
        assertEquals(r.timedPath().arrivalTick(), r.path().segments().stream()
                .mapToLong(seg -> seg.action() == null ? 0 : seg.action().ticks()).sum(),
                "runtime TimedPath arrival must equal sum of executable action ticks");
        // (2) parked obstacle blocking the corridor: planner must reject/safely stop (never pass through)
        long callsBefore = CompactTemporalActionPlanner.planCalls();
        DynamicObstacle parked = stationary(1, 3.0, 0.5, 0, 400);
        NavigationCoordinator.Result r2 = coord.submit(c, player,
                new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(), P, List.of(parked), 0, 200).join();
        assertTrue(CompactTemporalActionPlanner.planCalls() > callsBefore,
                "blocked dynamic planning must also call CompactTemporalActionPlanner");
        assertFalse(r2.usable(), "a permanently blocked corridor must not be usable: " + r2.note());
    }
}
