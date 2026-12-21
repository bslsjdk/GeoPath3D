package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Half-line origin + t*direction (t >= 0). Zero direction is rejected. */
public final class Ray3D {
    private final Vector3 origin;
    private final Vector3 direction;

    public Ray3D(Vector3 origin, Vector3 direction) {
        if (origin == null || direction == null) throw new IllegalArgumentException("origin and direction required");
        Vector3 d = direction.tryNormalize(NumericTolerance.DEFAULT);
        if (d == null) throw new IllegalArgumentException("Ray3D direction must be non-zero");
        this.origin = origin;
        this.direction = d;
    }
    public Vector3 origin() { return origin; }
    public Vector3 direction() { return direction; }
    public Vector3 pointAt(double t) {
        if (t < 0 || !Double.isFinite(t)) throw new IllegalArgumentException("t must be finite and >= 0");
        return origin.add(direction.scale(t));
    }
}
