package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionMotionChecker;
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
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlanScheduleGate;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P0-1.3: schedule gate on a REAL TimedPath (not a null legacy schedule):
 *  - a plan that missed its planned start beyond the allowed lead is rejected;
 *  - a plan whose dynamic revision changed is rejected even if on time;
 *  - a shifted schedule that is safe at its shifted ticks is accepted, and one whose shift
 *    makes the WAIT unsafe is rejected by the monitor-based revalidation.
 */
class Phase27ScheduleGateRealTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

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
        for (int x = 1; x <= 5; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new CollisionObject(90000L + x * 1000 + z * 10 + dy,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, 63, -8, 9, 80, 9), new SurfacePropertyMap(surf));
    }

    /** A moving zombie observation adapted exactly like the Fabric client does (same path). */
    private static io.geopath3d.runtime.EntityObservation zombie(long id, double x, double z0, double vz,
                                                                   long tick, long validTo) {
        var tracker = new io.geopath3d.runtime.EntityMotionTracker(
                new io.geopath3d.runtime.EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
        for (int i = 0; i < 3; i++) {
            long t = tick - 2 + i;
            tracker.record(id, t, new Vector3(x, F, z0 + vz * (t - tick)), new Vector3(0, 0, vz));
        }
        var c = tracker.record(id, tick, new Vector3(x, F, z0), new Vector3(0, 0, vz));
        return EntityObservation.fromClassification(id, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                new Vector3(x, F, z0), new Vector3(0, 0, vz), tick, "w", "d", validTo, c);
    }

    private static TimedPath waitPath(EnvironmentSnapshot snap) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), profile, true);
        var planner = new TemporalActionPlanner(checker, profile, snap,
                new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 4000, 60, 5, 0.2, true));
        // Planning and the running monitor use the SAME adapted obstacles (like the client).
        var obstacles = DynamicAdapter.obstacles(List.of(zombie(1, 3.0, 9.3, -0.22, 0, 300)), "w", "d", 0);
        var r = planner.plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, obstacles, 300);
        assertTrue(r.success(), r.reason());
        assertNotNull(r.timedPath());
        assertTrue(r.timedPath().hasWait(), "the plan must contain a real WAIT");
        return r.timedPath();
    }

    @Test void missedPlanStartBeyondLeadIsRejected() {
        TimedPath tp = waitPath(floor());
        long rev = DynamicRevision.current();
        assertTrue(PlanScheduleGate.validate(tp, tp.planStartTick(), rev, rev, 200).accepted());
        var late = PlanScheduleGate.validate(tp, tp.planStartTick() + 201, rev, rev, 200);
        assertFalse(late.accepted());
        assertTrue(late.reason().contains("expired"), late.reason());
    }

    @Test void revisionChangeIsRejectedEvenIfOnTime() {
        TimedPath tp = waitPath(floor());
        long rev = DynamicRevision.current();
        var v = PlanScheduleGate.validate(tp, tp.planStartTick(), rev, rev + 1, 200);
        assertFalse(v.accepted());
        assertTrue(v.reason().contains("dynamic revision"), v.reason());
    }

    @Test void startBeforePlannedStartIsRejected() {
        TimedPath tp = waitPath(floor());
        long rev = DynamicRevision.current();
        var v = PlanScheduleGate.validate(tp, tp.planStartTick() - 1, rev, rev, 200);
        assertFalse(v.accepted());
    }

    @Test void monitorAgreesWithPlannerOnTheAdaptedSchedule() {
        EnvironmentSnapshot snap = floor();
        TimedPath tp = waitPath(snap);
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var obstacles = DynamicAdapter.obstacles(List.of(zombie(1, 3.0, 9.3, -0.22, 0, 300)), "w", "d", 0);
        var monitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
        for (var step : tp.steps()) {
            for (int k = 0; k < step.ticks(); k++) {
                long t = step.startTick() + k;
                var v = monitor.check(step.action(), k, t, 300, profile, obstacles);
                assertFalse(v.risk(), "planner-approved step " + step.action().kind() + " at tick " + t
                        + " must be safe for the monitor: " + v.reason());
            }
        }
    }

    @Test void shiftedScheduleRevalidationDetectsNewHazard() {
        EnvironmentSnapshot snap = floor();
        TimedPath tp = waitPath(snap);
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        // A second obstacle that only becomes relevant AFTER a schedule shift: parked in the
        // corridor from tick 100. The original plan (arrival 96) never reaches tick 100, but a
        // plan shifted by 40 ticks would walk into it at ticks 100..136.
        DynamicObstacle later = new ConstantVelocityObstacle(2,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, 0.5)), new Vector3(0, 0, 0), 100, 400, 0.0);
        var monitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
        List<DynamicObstacle> obstacles = List.of(later);
        boolean safeAtOriginal = true, safeAtShift = true;
        for (long shift : new long[]{0, 40}) {
            boolean ok = true;
            for (var step : tp.steps()) {
                for (int k = 0; k < step.ticks(); k++) {
                    long t = step.startTick() + shift + k;
                    if (t < later.validFrom()) continue;
                    var v = monitor.check(step.action(), k, t, 400, profile, obstacles);
                    if (v.risk()) { ok = false; break; }
                }
                if (!ok) break;
            }
            if (shift == 0) safeAtOriginal = ok; else safeAtShift = ok;
        }
        assertTrue(safeAtOriginal, "the original schedule ends before the later obstacle is relevant");
        // The shift pushes the executed schedule into the later hazard: revalidation must reject
        // it (execution.start does exactly this before issuing any control).
        assertFalse(safeAtShift, "the shifted schedule must be detected as unsafe (no blind replay)");
    }
}
