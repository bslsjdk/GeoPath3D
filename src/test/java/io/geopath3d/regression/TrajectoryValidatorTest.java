package io.geopath3d.regression;

import io.geopath3d.dynamic.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-9: independent trajectory validator (kinematics + dynamic collision). */
class TrajectoryValidatorTest {
    private static Trajectory traj(List<TrajectoryPoint> pts) {
        return Trajectory.of(pts, null, true, null);
    }

    @Test void validStraightTrajectoryPassesWithNoObstacles() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(2,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(2,0,0), 2, MotionState.GROUNDED, 0)));
        var v = new TrajectoryValidator(VelocityProfile.defaults()).validate(t, List.of(), 0, 2);
        assertTrue(v.valid(), v.reason());
    }

    @Test void nonIncreasingTimeRejected() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0)));
        var v = new TrajectoryValidator(VelocityProfile.defaults()).validate(t, List.of(), 0, 2);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("time"));
    }

    @Test void speedOverVmaxRejected() {
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(100,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(100,0,0), 2, MotionState.GROUNDED, 0)));
        var v = new TrajectoryValidator(VelocityProfile.defaults()).validate(t, List.of(), 0, 2);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("vmax"));
    }

    @Test void dynamicObstacleCrossingDetectedSegmentWise() {
        // Agent goes +X; obstacle sphere moves -X and crosses mid-segment -> must be caught
        DynamicObstacle obs = new ConstantVelocityObstacle(1,
                new io.geopath3d.geometry.Sphere(0.6), Transform3D.translation(new Vector3(4,0,0)),
                new Vector3(-2,0,0), 0, 10, 0);
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), new Vector3(2,0,0), 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), new Vector3(2,0,0), 2, MotionState.GROUNDED, 0)));
        var v = new TrajectoryValidator(VelocityProfile.defaults()).validate(t, List.of(obs), 0, 2);
        assertFalse(v.valid(), "crossing dynamic obstacle must be detected");
        assertTrue(v.reason().contains("dynamic collision"));
    }

    @Test void predictionWindowBoundariesRespected() {
        // trajectory out to t=2, obstacle prediction only to t=1 -> reject
        DynamicObstacle obs = new ConstantVelocityObstacle(2,
                new io.geopath3d.geometry.Sphere(0.6), Transform3D.IDENTITY,
                Vector3.ZERO, 0, 1, 0);
        Trajectory t = traj(List.of(
                new TrajectoryPoint(new Vector3(0,0,0), Vector3.ZERO, 0, MotionState.GROUNDED, 0),
                new TrajectoryPoint(new Vector3(4,0,0), Vector3.ZERO, 2, MotionState.GROUNDED, 0)));
        var v = new TrajectoryValidator(VelocityProfile.defaults()).validate(t, List.of(obs), 0, 2);
        assertFalse(v.valid());
        assertTrue(v.reason().contains("prediction window"));
    }
}
