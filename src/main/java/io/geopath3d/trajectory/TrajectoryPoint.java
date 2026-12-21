package io.geopath3d.trajectory;

import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;

/** One time-stamped point on an executable trajectory. */
public record TrajectoryPoint(
        Vector3 position,
        Vector3 velocity,
        double time,
        MotionState motionState,
        double heading) {

    public TrajectoryPoint {
        if (position == null || velocity == null || motionState == null) throw new IllegalArgumentException("arguments required");
        if (!Double.isFinite(time)) throw new IllegalArgumentException("time must be finite");
    }
}
