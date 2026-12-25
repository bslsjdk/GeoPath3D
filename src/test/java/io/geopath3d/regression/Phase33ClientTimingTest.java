package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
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
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlanScheduleGate;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.runtime.TickClock;
import io.geopath3d.runtime.TimedPath;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-33 P0: absolute vs local tick time-axis tests.
 *
 * Root cause: ClientPhase26Acceptance.submitPlan() passed execution.ticks() (a LOCAL counter
 * reset to 0 by every start()) as the observation tick of submitDynamic(), while the start gate
 * (PlanScheduleGate / TickClock) compares against the GLOBAL absolute client tick. When the
 * global clock is 600+ ticks ahead of the local counter, a valid plan is rejected as
 * "started N ticks late".
 */
class Phase33ClientTimingTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot floor() {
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
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, 63, -8, 9, 80, 9), new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static TimedPath schedule(long planStart, long arrival) {
        EnvironmentSnapshot snap = floor();
        var prof = profile(snap);
        var world = new CollisionWorld(snap);
        var checker = new ActionMotionChecker(world, prof, true);
        var gen = new ActionGenerator(prof, world);
        var r1 = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), true);
        var r2 = gen.generate(new Vector3(1.5, F, 0.5), new Vector3(2.5, F, 0.5), true);
        assertTrue(r1.ok() && r2.ok(), "action generation must succeed");
        Path p = Path.ofWithSegments(List.of(new Vector3(0.5, F, 0.5), r1.action().end(), r2.action().end()),
                List.of(PathSegment.ofAction(r1.action()), PathSegment.ofAction(r2.action())), prof, 1L);
        long actualArrival = planStart + r1.action().ticks() + r2.action().ticks();
        return TimedPath.of(p, planStart, actualArrival, DynamicRevision.current());
    }

    @Test void tickClockIsGlobalMonotonicAndResettableOnlyForTesting() {
        TickClock.resetForTesting();
        long a = TickClock.current();
        TickClock.advance();
        TickClock.advance();
        long b = TickClock.current();
        assertTrue(b >= a + 2, "TickClock must advance monotonically across observations/planning/execution");
        TickClock.resetForTesting();
    }

    @Test void localExecutionCounterMisusedAsAbsoluteTickIsRejectedByGate() {
        TickClock.resetForTesting();
        // simulate a long-running client session: the absolute clock is 1500 ticks ahead of a
        // freshly started execution's LOCAL counter (which is 0).
        for (int i = 0; i < 1500; i++) TickClock.advance();
        long globalNow = TickClock.current();
        long localCounter = 0; // execution.ticks() after start() resets to 0
        long planStartFromLocal = localCounter + 5; // plan started 5 local ticks ago

        // The buggy path: planStart recorded from the LOCAL counter, gate compares with GLOBAL.
        TimedPath badPlan = schedule(planStartFromLocal, 0);
        var bad = PlanScheduleGate.validate(badPlan, globalNow, DynamicRevision.current(),
                DynamicRevision.current(), 600);
        assertFalse(bad.accepted(), "local tick misused as absolute must be rejected");
        assertTrue(bad.reason().contains("late"), "rejection must be the schedule-expired gate: " + bad.reason());

        // The fixed path: planStart recorded from TickClock (absolute).
        TimedPath goodPlan = schedule(globalNow - 5, 0);
        var good = PlanScheduleGate.validate(goodPlan, globalNow, DynamicRevision.current(),
                DynamicRevision.current(), 600);
        assertTrue(good.accepted(), "absolute-tick plan must be accepted: " + good.reason());
    }

    @Test void allowedLeadIsNotSilentlyRelaxed() {
        TickClock.resetForTesting();
        for (int i = 0; i < 2000; i++) TickClock.advance();
        long now = TickClock.current();
        TimedPath stale = schedule(now - 601, 0);
        var v = PlanScheduleGate.validate(stale, now, DynamicRevision.current(), DynamicRevision.current(), 600);
        assertFalse(v.accepted(), "601 ticks late must still be rejected with the 600-tick gate");
        TimedPath ok = schedule(now - 600, 0);
        assertTrue(PlanScheduleGate.validate(ok, now, DynamicRevision.current(),
                DynamicRevision.current(), 600).accepted(), "600 ticks late is the boundary and accepted");
    }

    @Test void schedulePlanStartEqualsObservationTickOnTheSameAbsoluteAxis() {
        TickClock.resetForTesting();
        for (int i = 0; i < 3000; i++) TickClock.advance();
        long obsTick = TickClock.current();
        EnvironmentSnapshot snap = floor();
        var prof = profile(snap);
        var world = new CollisionWorld(snap);
        var checker = new ActionMotionChecker(world, prof, true);
        var planner = new io.geopath3d.runtime.CompactTemporalActionPlanner(checker, prof, snap,
                new io.geopath3d.runtime.CompactTemporalActionPlanner.Config(
                        io.geopath3d.runtime.CompactTemporalActionPlanner.Mode.ASTAR, 4000, 60, 5, 0.2, true));
        var r = planner.plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), obsTick, List.of(), obsTick + 300);
        assertTrue(r.success(), r.reason());
        assertNotNull(r.timedPath());
        assertEquals(obsTick, r.timedPath().planStartTick(),
                "planStartTick must equal the absolute observation tick used for submitDynamic");
        assertEquals(r.arrivalTick(), r.timedPath().arrivalTick());
        assertTrue(r.arrivalTick() > obsTick);
    }

    @Test void shiftedScheduleUsesFutureStepTickAsStepStartNotAsNow() {
        // Regression for the Phase27 gate bug: revalidateShiftedSchedule passed the FUTURE step
        // tick as the monitor's "now" tick. With a short observation window a future step is
        // then misread as "expired now". checkFutureStep validates a step starting at a future
        // absolute tick over the observation window.
        EnvironmentSnapshot snap = floor();
        var prof = profile(snap);
        var world = new CollisionWorld(snap);
        var gen = new ActionGenerator(prof, world);
        Action walk = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), true).action();
        assertNotNull(walk);

        long now = 1000;
        long horizon = 200;
        long stepStart = 1040; // future step start
        var ob = new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(6.0, F, 6.0)), new Vector3(0, 0, 0), now, now + horizon, 0.02);
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);

        var future = monitor.checkFutureStep(walk, stepStart, now + horizon, prof, List.of(ob));
        assertFalse(future.risk(), "future step within the prediction window must be safe: " + future.reason());

        // A step that ends beyond the observation window must still be rejected (no extension).
        var beyond = monitor.checkFutureStep(walk, now + horizon - 2, now + horizon, prof, List.of(ob));
        assertTrue(beyond.risk(), "step beyond prediction window must be risk: " + beyond.reason());
    }

    @Test void expiredPredictionStillRejectedAtFutureStep() {
        EnvironmentSnapshot snap = floor();
        var prof = profile(snap);
        var world = new CollisionWorld(snap);
        var gen = new ActionGenerator(prof, world);
        Action walk = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), true).action();
        assertNotNull(walk);
        long now = 1000;
        // obstacle expired long before the step, positioned in the path
        var expired = new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(1.0, F, 0.5)), new Vector3(0, 0, 0), now - 100, now - 50, 0.02);
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        // an expired obstacle is dropped by DynamicAdapter (never extrapolated); directly checking
        // with it must not report safe
        var v = monitor.checkFutureStep(walk, now + 10, now + 200, prof, List.of(expired));
        assertTrue(v.risk(), "expired prediction overlapping the step must be risk: " + v.reason());
    }

    @Test void dynamicAdapterWindowIsOnAbsoluteAxisAndNeverExtrapolates() {
        TickClock.resetForTesting();
        for (int i = 0; i < 500; i++) TickClock.advance();
        long obsTick = TickClock.current();
        var tracker = new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.08, 0.02, 0.02, 0.12, 4.0, 3.0));
        EntityMotionTracker.Classification c = null;
        for (long t = obsTick - 3; t <= obsTick; t++)
            c = tracker.record(7, t, new Vector3(1.0, F, 0.5 + 0.1 * (t - obsTick)), new Vector3(0, 0, 0.1));
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(), "straight motion must be constant velocity");
        EntityObservation o = EntityObservation.fromClassification(7, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                new Vector3(1.0, F, 0.5), new Vector3(0, 0, 0.1), obsTick, "w", "overworld", obsTick + 100, c);
        var obstacles = DynamicAdapter.obstacles(List.of(o), "w", "overworld", obsTick);
        assertEquals(1, obstacles.size());
        DynamicObstacle ob = obstacles.get(0);
        assertEquals(obsTick, ob.validFrom(), "validFrom must be the absolute observation tick");
        assertEquals(obsTick + 100, ob.validTo(), "validTo must be on the same absolute axis");
        // expired at nowTick > validTo -> dropped, never extrapolated
        assertTrue(DynamicAdapter.obstacles(List.of(o), "w", "overworld", obsTick + 101).isEmpty(),
                "expired observation must be dropped, never extrapolated");
    }
}
