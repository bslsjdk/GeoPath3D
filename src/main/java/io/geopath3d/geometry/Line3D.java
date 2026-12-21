package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Infinite line through origin with a non-zero direction. */
public final class Line3D {
    private final Vector3 origin;
    private final Vector3 direction; // unit

    public Line3D(Vector3 origin, Vector3 direction) {
        if (origin == null || direction == null) throw new IllegalArgumentException("origin and direction required");
        Vector3 d = direction.tryNormalize(NumericTolerance.DEFAULT);
        if (d == null) throw new IllegalArgumentException("Line3D direction must be non-zero");
        this.origin = origin;
        this.direction = d;
    }
    public Vector3 origin() { return origin; }
    public Vector3 direction() { return direction; }
    public Vector3 pointAt(double t) { return origin.add(direction.scale(t)); }
    public double distanceToPoint(Vector3 p) { return p.subtract(origin).cross(direction).length(); }
}
