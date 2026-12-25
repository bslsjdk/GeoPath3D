package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.ActionTrajectory;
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

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P0-1 red tests: a WAIT decided by the time-expanded planner must be a REAL executable
 * step in the returned path, not a number lost during path reconstruction.
 *
 * Phase 26 behavior: TemporalActionPlanner/SippActionPlanner reconstruct only via != null
 * actions, so the returned Path contains no wait; arrivalTick includes the wait but the path
 * duration does not, and the executor starts moving immediately.
 */
class Phase27TimedPathTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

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
        // corridor walls x=1..5 z=±1..3 (same as Phase 25 planner tests)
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

    private static TemporalActionPlanner planner(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode,
                                                 boolean allowWait, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        var cfg = new TemporalActionPlanner.Config(mode, maxExp, 60, 5, 0.2, allowWait);
        return new TemporalActionPlanner(checker, profile, snap, cfg);
    }

    /** Obstacle occupying the corridor while the unobstructed walk would cross x=3 (~ticks 37..43). */
    private static DynamicObstacle movingBlocker() {
        return new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 9.3)), new Vector3(0, 0, -0.22), 0, 80, 0.0);
    }

    @Test void timeExpandedPlannerReturnsWaitInExecutablePath() {
        var snap = floor();
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(movingBlocker()), 300);
        assertTrue(r.success(), r.reason());
        boolean hasWait = r.path().segments().stream()
                .anyMatch(s -> s.hasAction() && s.action().kind() == ActionKind.WAIT);
        assertTrue(hasWait, "planner-proven WAIT must appear as a real executable segment, not be dropped: "
                + r.path().segments().size() + " segments, arrival=" + r.arrivalTick());
    }

    @Test void pathDurationEqualsPlannedArrivalTick() {
        var snap = floor();
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(movingBlocker()), 300);
        assertTrue(r.success(), r.reason());
        int sum = 0;
        for (var seg : r.path().segments()) {
            assertTrue(seg.hasAction(), "every segment must carry a real action");
            sum += seg.action().ticks();
        }
        assertEquals(r.arrivalTick(), sum,
                "Path duration (sum of action ticks incl. WAIT) must equal planned arrivalTick");
    }

    @Test void waitActionIsGroundedRestWithZeroControl() {
        var snap = floor();
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(movingBlocker()), 300);
        assertTrue(r.success(), r.reason());
        for (var seg : r.path().segments()) {
            if (!seg.hasAction() || seg.action().kind() != ActionKind.WAIT) continue;
            Action wait = seg.action();
            assertTrue(wait.isMacroBoundary(), "WAIT must be a grounded rest-to-rest macro");
            assertEquals(wait.start(), wait.end(), "WAIT must not move the player");
            for (var s : wait.trajectory().samples()) {
                assertTrue(s.onGround(), "WAIT must be on the ground every tick");
                assertEquals(0.0, s.control().forward(), 0.0, "WAIT forward must be 0");
                assertEquals(0.0, s.control().sideways(), 0.0, "WAIT sideways must be 0");
                assertFalse(s.control().jumping(), "WAIT must not jump");
            }
        }
    }

    @Test void timedPathCarriesScheduleAndDynamicRevision() {
        var snap = floor();
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(movingBlocker()), 300);
        assertTrue(r.success(), r.reason());
        assertNotNull(r.timedPath(), "planner must return the timed schedule alongside the path");
        assertEquals(0, r.timedPath().planStartTick());
        assertEquals(r.arrivalTick(), r.timedPath().arrivalTick());
        long t = 0;
        for (var step : r.timedPath().steps()) {
            assertEquals(t, step.startTick(), "steps must be contiguous on the absolute tick axis");
            assertTrue(step.ticks() > 0);
            t += step.ticks();
        }
        assertEquals(r.arrivalTick(), t, "timed schedule must end at the arrival tick");
        assertTrue(r.timedPath().dynamicRevision() >= 0, "timed path must record the dynamic revision it was planned against");
    }

    @Test void staticBlockerFailsAndNoWaitIsDroppedWithoutWait() {
        // with WAIT disabled, the moving blocker must not be solved by an invisible wait
        var snap = floor();
        var noWait = planner(snap, TemporalActionPlanner.Mode.ASTAR, false, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(movingBlocker()), 300);
        if (noWait.success()) {
            boolean hasWait = noWait.path().segments().stream()
                    .anyMatch(s -> s.hasAction() && s.action().kind() == ActionKind.WAIT);
            assertFalse(hasWait, "WAIT must not appear when allowWait=false");
        }
    }
}
