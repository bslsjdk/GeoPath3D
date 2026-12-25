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
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-33 P0: real WAIT scenario geometry and shifted-schedule verification.
 *
 * Real-client evidence (run 51814082085, safe_wait): first plan = WAIT:20@6190 WALK:19@6210...
 * arrival=6324 planStart=6190. At start time nowAbs=6241 (shift=51) the shifted schedule was
 * rejected by the gate: "step WALK at tick 6262: obstacle prediction expired". After replanning
 * the zombie had already crossed, so the plan became plain WALK (no WAIT) and the strict
 * WAIT assertion failed. Two defects combined:
 *   (1) the gate called monitor.check(action, k, FUTURE tick, ...) — treating a future step
 *       tick as "now", so any step past the short observation window looked "expired";
 *   (2) the scenario geometry (5.0 blocks away at -0.10 blocks/tick) crossed the lane ~50
 *       ticks after planStart — inside the planning/publish latency — so the WAIT was no
 *       longer necessary when execution actually started.
 *
 * This test proves, with the real planner + real DynamicAdapter + real DynamicCollisionDetector:
 *   - the new geometry requires a REAL WAIT action (waitTicks > 0, zero displacement,
 *     grounded every tick, zero control) and the direct walk without WAIT is worse/unsafe;
 *   - the shifted schedule remains safe for start delays 10..90 ticks;
 *   - simulated execution of the shifted schedule never collides with the true zombie motion;
 *   - the compact planner produces the same WAIT semantics as the reference.
 */
class Phase33WaitExecutionTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final double Z_OFF = 5.5;
    private static final double VZ = -0.20;

    private static EnvironmentSnapshot corridor() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -2; x <= 10; x++)
            for (int z = -4; z <= 4; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long id = 50000;
        for (int x = 1; x <= 5; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new CollisionObject(id++,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -4, 11, 80, 5), new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static List<DynamicObstacle> realObstacles(long planStart, double zAtPlan, double vz, long window) {
        EntityMotionTracker tracker = new EntityMotionTracker(
                new EntityMotionTracker.Config(3, 0.08, 0.02, 0.02, 0.12, 4.0, 3.0));
        EntityMotionTracker.Classification c = null;
        for (long t = planStart - 3; t <= planStart; t++)
            c = tracker.record(12345, t, new Vector3(3.0, F, zAtPlan + vz * (t - planStart)), new Vector3(0, 0, vz));
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(),
                "straight-line zombie must classify as constant velocity: " + c.reason());
        EntityObservation obs = EntityObservation.fromClassification(12345, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                new Vector3(3.0, F, zAtPlan), new Vector3(0, 0, vz), planStart, "w", "overworld",
                planStart + window, c);
        return DynamicAdapter.obstacles(List.of(obs), "w", "overworld", planStart);
    }

    @Test void newGeometryProducesRealWaitInBothPlanners() {
        EnvironmentSnapshot snap = corridor();
        long planStart = 1000;
        List<DynamicObstacle> obs = realObstacles(planStart, 0.5 + Z_OFF, VZ, 900);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);

        var ref = new TemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), profile(snap), true),
                profile(snap), snap, new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, true))
                .plan(s, g, planStart, obs, planStart + 900);
        assertTrue(ref.success(), "reference planner must find a path: " + ref.reason());
        assertTrue(ref.timedPath().hasWait(), "reference plan must contain WAIT");
        assertTrue(ref.timedPath().waitTicks() > 0);

        var cmp = new CompactTemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), profile(snap), true),
                profile(snap), snap, new CompactTemporalActionPlanner.Config(
                CompactTemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, true))
                .plan(s, g, planStart, obs, planStart + 900);
        assertTrue(cmp.success(), "compact planner must find a path: " + cmp.reason());
        assertTrue(cmp.timedPath().hasWait(), "compact plan must contain WAIT");
        assertEquals(ref.arrivalTick(), cmp.arrivalTick(), "both planners must agree on optimal arrival");
        assertEquals(ref.timedPath().waitTicks(), cmp.timedPath().waitTicks(), "both planners must agree on wait ticks");

        // WAIT action contract: zero displacement, grounded every tick, zero control
        boolean foundWait = false;
        for (PathSegment seg : cmp.path().segments()) {
            Action a = seg.action();
            if (a == null || a.kind() != ActionKind.WAIT) continue;
            foundWait = true;
            assertEquals(a.start(), a.end(), "WAIT must not move the player");
            assertTrue(a.ticks() > 0, "WAIT ticks must be > 0");
            for (var smp : a.trajectory().samples()) {
                assertTrue(smp.onGround(), "WAIT must stay grounded every tick");
                assertEquals(0.0, smp.control().forward(), 0.0, "WAIT forward must be 0");
                assertEquals(0.0, smp.control().sideways(), 0.0, "WAIT sideways must be 0");
                assertFalse(smp.control().jumping(), "WAIT must not jump");
            }
        }
        assertTrue(foundWait, "executable path must contain a real WAIT segment");
    }

    @Test void directWalkWithoutWaitIsNotTheChosenPlan() {
        EnvironmentSnapshot snap = corridor();
        long planStart = 1000;
        List<DynamicObstacle> obs = realObstacles(planStart, 0.5 + Z_OFF, VZ, 900);
        Vector3 s = new Vector3(0.5, F, 0.5), g = new Vector3(4.5, F, 0.5);
        var noWait = new TemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), profile(snap), true),
                profile(snap), snap, new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, false))
                .plan(s, g, planStart, obs, planStart + 900);
        var withWait = new TemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), profile(snap), true),
                profile(snap), snap, new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, true))
                .plan(s, g, planStart, obs, planStart + 900);
        assertTrue(withWait.success());
        // The direct-walk-only search cannot finish as fast: it must detour/dance (more actions)
        // or fail. WAIT is therefore the better safe plan.
        if (noWait.success()) {
            assertTrue(noWait.arrivalTick() >= withWait.arrivalTick(),
                    "no-WAIT plan must not be faster than the WAIT plan");
            assertTrue(noWait.path().segments().size() > withWait.path().segments().size()
                            || noWait.arrivalTick() > withWait.arrivalTick(),
                    "no-WAIT plan must be worse (more segments or later arrival)");
        }
    }

    @Test void shiftedScheduleStaysSafeForRealStartLatency() {
        EnvironmentSnapshot snap = corridor();
        long planStart = 1000;
        double zAtPlan = 0.5 + Z_OFF;
        List<DynamicObstacle> obs = realObstacles(planStart, zAtPlan, VZ, 900);
        var prof = profile(snap);
        var ref = new TemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), prof, true),
                prof, snap, new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, true))
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), planStart, obs, planStart + 900);
        assertTrue(ref.success() && ref.timedPath().hasWait());
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        for (long shift : new long[]{10, 30, 51, 70, 90}) {
            long startAbs = planStart + shift;
            double zAtStart = zAtPlan + VZ * shift;
            List<DynamicObstacle> fresh = realObstacles(startAbs, zAtStart, VZ, 900);
            long windowEnd = startAbs + 900;
            for (TimedPath.Step step : ref.timedPath().steps()) {
                long stepStart = step.startTick() + shift;
                var v = monitor.checkFutureStep(step.action(), stepStart, windowEnd, prof, fresh);
                assertFalse(v.risk(), "shift=" + shift + " step " + step.action().kind()
                        + " at " + stepStart + " must remain safe: " + v.reason());
            }
        }
    }

    @Test void simulatedShiftedExecutionNeverCollidesAndReachesGoal() {
        EnvironmentSnapshot snap = corridor();
        long planStart = 1000;
        double zAtPlan = 0.5 + Z_OFF;
        List<DynamicObstacle> obs = realObstacles(planStart, zAtPlan, VZ, 900);
        var prof = profile(snap);
        var ref = new TemporalActionPlanner(new ActionMotionChecker(new CollisionWorld(snap), prof, true),
                prof, snap, new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 15000, 60, 5, 0.2, true))
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), planStart, obs, planStart + 900);
        assertTrue(ref.success());
        Vector3 goal = new Vector3(4.5, F, 0.5);
        for (long shift : new long[]{20, 51, 80}) {
            long t = planStart + shift;
            Vector3 pos = ref.path().waypoints().get(0);
            for (TimedPath.Step step : ref.timedPath().steps()) {
                Action a = step.action();
                var samples = a.trajectory().samples();
                long first = samples.get(0).tick();
                for (var smp : samples) {
                    long ts = t + (smp.tick() - first);
                    double zOb = zAtPlan + VZ * (ts - planStart);
                    AABB bA = prof.collisionShape().worldBounds(Transform3D.translation(smp.position()));
                    AABB bO = new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35))
                            .worldBounds(Transform3D.translation(new Vector3(3.0, F, zOb)));
                    assertFalse(bA.intersects(bO), "shift=" + shift + " collided with true zombie at tick " + ts);
                }
                pos = a.end();
                t += step.ticks();
            }
            assertTrue(pos.distance(goal) <= 0.5, "shift=" + shift + " must reach the goal: " + pos);
        }
    }
}
