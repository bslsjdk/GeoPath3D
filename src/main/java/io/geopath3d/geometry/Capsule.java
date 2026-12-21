package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/** Capsule from local point a to local point b with radius r (segment + sphere sweep). */
public final class Capsule implements Shape3D {
    private final Vector3 a;
    private final Vector3 b;
    private final double radius;

    public Capsule(Vector3 a, Vector3 b, double radius) {
        if (a == null || b == null) throw new IllegalArgumentException("capsule endpoints required");
        if (!Double.isFinite(radius) || radius < 0) throw new IllegalArgumentException("capsule radius must be >= 0");
        this.a = a; this.b = b; this.radius = radius;
    }
    public Vector3 a() { return a; }
    public Vector3 b() { return b; }
    public double radius() { return radius; }
    @Override public AABB localBounds() {
        return new AABB(
                new Vector3(Math.min(a.x(), b.x()) - radius, Math.min(a.y(), b.y()) - radius, Math.min(a.z(), b.z()) - radius),
                new Vector3(Math.max(a.x(), b.x()) + radius, Math.max(a.y(), b.y()) + radius, Math.max(a.z(), b.z()) + radius));
    }
    @Override public AABB worldBounds(Transform3D transform) {
        Vector3 wa = transform.transformPoint(a), wb = transform.transformPoint(b);
        return new AABB(
                new Vector3(Math.min(wa.x(), wb.x()) - radius, Math.min(wa.y(), wb.y()) - radius, Math.min(wa.z(), wb.z()) - radius),
                new Vector3(Math.max(wa.x(), wb.x()) + radius, Math.max(wa.y(), wb.y()) + radius, Math.max(wa.z(), wb.z()) + radius));
    }
}
