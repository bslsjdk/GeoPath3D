package io.geopath3d.interaction;

import io.geopath3d.math.Vector3;

/** One standable interaction position with the orientation needed to aim at the target. */
public record InteractionStand(Vector3 feetPosition, float yawDegrees, float pitchDegrees,
                               double eyeDistance, double horizontalTolerance, double verticalTolerance) {
    public InteractionStand {
        if (feetPosition == null) throw new IllegalArgumentException("feetPosition required");
        if (!(eyeDistance >= 0) || !Double.isFinite(eyeDistance))
            throw new IllegalArgumentException("eyeDistance must be finite and >= 0");
        if (!(horizontalTolerance >= 0) || !Double.isFinite(horizontalTolerance))
            throw new IllegalArgumentException("horizontalTolerance must be finite and >= 0");
        if (!(verticalTolerance >= 0) || !Double.isFinite(verticalTolerance))
            throw new IllegalArgumentException("verticalTolerance must be finite and >= 0");
        if (!Float.isFinite(yawDegrees) || !Float.isFinite(pitchDegrees))
            throw new IllegalArgumentException("orientation must be finite");
    }
}
