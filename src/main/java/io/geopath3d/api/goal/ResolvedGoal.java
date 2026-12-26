package io.geopath3d.api.goal;

import io.geopath3d.math.Vector3;

/**
 * One concrete resolved goal: the feet position the player must reach, the expected orientation
 * (NaN when no orientation is required) and the tolerances mc-ai uses to verify arrival.
 */
public record ResolvedGoal(Vector3 feetPosition, float yawDegrees, float pitchDegrees,
                           double horizontalTolerance, double verticalTolerance) {
    public ResolvedGoal {
        if (feetPosition == null) throw new IllegalArgumentException("feetPosition required");
        if (!(horizontalTolerance >= 0) || !Double.isFinite(horizontalTolerance))
            throw new IllegalArgumentException("horizontalTolerance must be finite and >= 0");
        if (!(verticalTolerance >= 0) || !Double.isFinite(verticalTolerance))
            throw new IllegalArgumentException("verticalTolerance must be finite and >= 0");
        if (Float.isInfinite(yawDegrees) || Float.isInfinite(pitchDegrees))
            throw new IllegalArgumentException("orientation must be finite or NaN");
    }

    public boolean hasOrientation() { return !Float.isNaN(yawDegrees) && !Float.isNaN(pitchDegrees); }
}
