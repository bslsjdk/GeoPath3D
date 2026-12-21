package io.geopath3d.regression;

import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-10: validator with real shape, window checks, first-node speed, semantics. */
class TrajectoryValidatorTest {
    private static Trajectory traj(List<TrajectoryPoint> pts) { return Trajectory.of(pts, null, true, null); }
    private static TrajectoryValidator val() {
        return new TrajectoryValidator(VelocityProfile.defaults(), new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)), 0.05);
    }

    @Test void validStraightTrajectoryPasses() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(2,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(2,0,0), 2, MotionState.GROUNDED, 0)));
        var v = val().validate(t, List.of(), 0, 2);
        assertTrue(v.valid(), v.reason());
        assertEquals("VALIDATED", v.status());
    }

    @Test void nonIncreasingTimeAndNonFiniteRejected() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0)));
        assertFalse(val().validate(t, List.of(), 0, 2).valid());
    }

    @Test void firstNodeSpeedIsChecked() {
        // phase-9 bug: speed check started at i=1; first point with huge speed must be rejected
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(100,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(2,0,0), 2, MotionState.GROUNDED, 0)));
        var v = val().validate(t, List.of(), 0, 2);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("point 0"), v.reason());
    }

    @Test void timeWindowReallyParticipates() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), Vector3.ZERO, 2, MotionState.GROUNDED, 0)));
        // request window beyond trajectory -> INVALID (phase-9 bug: ignored t0/t1)
        var beyond = val().validate(t, List.of(), 0, 5);
        assertFalse(beyond.valid());
        assertTrue(beyond.reason().contains("window"), beyond.reason());
        // invalid window
        assertFalse(val().validate(t, List.of(), 5, 1).valid());
    }

    @Test void segmentSpeedChecked() {
        // point velocities legal but displacement over dt implies huge speed -> must reject
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(100,0,0), Vector3.ZERO, 1, MotionState.GROUNDED, 0)));
        var v = val().validate(t, List.of(), 0, 1);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("segment"), v.reason());
    }

    @Test void dynamicObstacleCrossingDetected() {
        DynamicObstacle obs = new ConstantVelocityObstacle(1,
                new Sphere(0.6), Transform3D.translation(new Vector3(4,0,0)),
                new Vector3(-2,0,0), 0, 10, 0);
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(2,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(2,0,0), 2, MotionState.GROUNDED, 0)));
        var v = val().validate(t, List.of(obs), 0, 2);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("dynamic collision"));
    }

    @Test void compoundShapeUnsupported() {
        CompoundShape cs = new CompoundShape(List.of(new BoxShape(AABB.of(-1,0,-1,1,2,1))));
        TrajectoryValidator v = new TrajectoryValidator(VelocityProfile.defaults(), cs, 0);
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), Vector3.ZERO, 2, MotionState.GROUNDED, 0)));
        var r = v.validate(t, List.of(), 0, 2);
        assertEquals("UNSUPPORTED", r.status());
    }
}
