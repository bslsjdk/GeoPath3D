package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/** Sphere centered at local origin with non-negative radius. */
public final class Sphere implements Shape3D {
    private final double radius;

    public Sphere(double radius) {
        if (!Double.isFinite(radius) || radius < 0) throw new IllegalArgumentException("sphere radius must be finite and >= 0");
        this.radius = radius;
    }
    public double radius() { return radius; }
    public Vector3 center(Transform3D transform) { return transform.transformPoint(Vector3.ZERO); }
    @Override public AABB localBounds() { return AABB.of(-radius, -radius, -radius, radius, radius, radius); }
    @Override public AABB worldBounds(Transform3D transform) {
        Vector3 c = transform.transformPoint(Vector3.ZERO);
        return AABB.of(c.x() - radius, c.y() - radius, c.z() - radius, c.x() + radius, c.y() + radius, c.z() + radius);
    }
}
