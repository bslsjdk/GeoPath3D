package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Plane n·p = d with unit normal. Zero normal is rejected. */
public final class Plane3D {
    private final Vector3 normal;
    private final double offset;

    public Plane3D(Vector3 normal, double offset) {
        if (normal == null) throw new IllegalArgumentException("normal required");
        Vector3 n = normal.tryNormalize(NumericTolerance.DEFAULT);
        if (n == null) throw new IllegalArgumentException("Plane3D normal must be non-zero");
        if (!Double.isFinite(offset)) throw new IllegalArgumentException("offset must be finite");
        this.normal = n;
        this.offset = offset;
    }

    public static Plane3D fromPointNormal(Vector3 point, Vector3 normal) {
        Vector3 n = normal.normalize(NumericTolerance.DEFAULT);
        return new Plane3D(n, n.dot(point));
    }

    public Vector3 normal() { return normal; }
    public double offset() { return offset; }
    public double signedDistance(Vector3 p) { return normal.dot(p) - offset; }
    public Vector3 project(Vector3 p) { return p.subtract(normal.scale(signedDistance(p))); }
    public Vector3 mirror(Vector3 p) { return p.subtract(normal.scale(2 * signedDistance(p))); }
    public boolean isOnPlane(Vector3 p, NumericTolerance tol) { return Math.abs(signedDistance(p)) <= tol.lengthEpsilon(signedDistance(p)); }
}
