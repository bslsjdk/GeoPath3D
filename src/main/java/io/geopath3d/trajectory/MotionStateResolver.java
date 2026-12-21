package io.geopath3d.trajectory;

import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;

/**
 * Resolves the motion state at a trajectory point. Returns null when the state cannot be
 * determined from the available model - the generator must then reject (not fabricate GROUNDED).
 */
@FunctionalInterface
public interface MotionStateResolver {
    MotionState resolve(Vector3 position, Vector3 velocity, double time);
}
