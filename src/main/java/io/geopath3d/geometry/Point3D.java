package io.geopath3d.geometry;

import io.geopath3d.math.Vector3;

/** Immutable point marker; coordinates must be finite. */
public record Point3D(double x, double y, double z) {
    public Point3D {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            throw new IllegalArgumentException("Point3D must be finite");
        }
    }
    public static Point3D of(double x, double y, double z) { return new Point3D(x, y, z); }
    public static Point3D of(Vector3 v) { return new Point3D(v.x(), v.y(), v.z()); }
    public Vector3 toVector3() { return new Vector3(x, y, z); }
    public double distance(Point3D o) { return toVector3().distance(o.toVector3()); }
}
