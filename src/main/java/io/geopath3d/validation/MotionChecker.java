package io.geopath3d.validation;

import io.geopath3d.math.Vector3;

/**
 * Checks whether the moving agent can travel in a straight line from one reference position to
 * another under the movement profile and environment. Implementations must validate continuous
 * swept collision along the whole line, not just endpoints.
 */
public interface MotionChecker {
    MoveCheck check(Vector3 from, Vector3 to);
}
