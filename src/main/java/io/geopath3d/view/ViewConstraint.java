package io.geopath3d.view;

import io.geopath3d.math.Vector3;

/**
 * Optional view constraint consumed by the optimizer only. The planner never sees this type.
 * Visibility failures are reported separately from geometric path failures.
 */
public record ViewConstraint(
        Vector3 target,
        double requiredVisibility,
        double allowedAngularRange,
        double rotationCost,
        VisibilityPolicy visibilityPolicy) {

    public enum VisibilityPolicy { PREFERRED, REQUIRED }

    public ViewConstraint {
        if (target == null) throw new IllegalArgumentException("target required");
        if (!(requiredVisibility >= 0 && requiredVisibility <= 1)) throw new IllegalArgumentException("requiredVisibility must be in [0,1]");
        if (!(allowedAngularRange >= 0) || !Double.isFinite(allowedAngularRange)) throw new IllegalArgumentException("allowedAngularRange must be >= 0");
        if (!(rotationCost >= 0) || !Double.isFinite(rotationCost)) throw new IllegalArgumentException("rotationCost must be >= 0");
        if (visibilityPolicy == null) throw new IllegalArgumentException("visibilityPolicy required");
    }

    public static ViewConstraint preferred(Vector3 target, double rotationCost) {
        return new ViewConstraint(target, 0.0, Math.PI, rotationCost, VisibilityPolicy.PREFERRED);
    }
}
