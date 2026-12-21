package io.geopath3d.math;

/** Immutable 3D double vector, right-handed (+X east, +Y up, +Z south). */
public record Vector3(double x, double y, double z) {
    public static final Vector3 ZERO = new Vector3(0, 0, 0);
    public static final Vector3 UNIT_X = new Vector3(1, 0, 0);
    public static final Vector3 UNIT_Y = new Vector3(0, 1, 0);
    public static final Vector3 UNIT_Z = new Vector3(0, 0, 1);

    public Vector3 {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            throw new IllegalArgumentException("Vector3 components must be finite");
        }
    }

    public static Vector3 of(double x, double y, double z) { return new Vector3(x, y, z); }

    public Vector3 add(Vector3 o) { return new Vector3(x + o.x, y + o.y, z + o.z); }
    public Vector3 add(double dx, double dy, double dz) { return new Vector3(x + dx, y + dy, z + dz); }
    public Vector3 subtract(Vector3 o) { return new Vector3(x - o.x, y - o.y, z - o.z); }
    public Vector3 scale(double s) { return new Vector3(x * s, y * s, z * s); }
    public Vector3 divide(double s) {
        if (s == 0.0 || !Double.isFinite(s)) throw new ArithmeticException("divide by zero or non-finite");
        return new Vector3(x / s, y / s, z / s);
    }
    public Vector3 negate() { return new Vector3(-x, -y, -z); }
    public double dot(Vector3 o) { return x * o.x + y * o.y + z * o.z; }
    public Vector3 cross(Vector3 o) {
        return new Vector3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
    }
    public double lengthSquared() { return x * x + y * y + z * z; }
    public double length() { return Math.sqrt(lengthSquared()); }
    public double distanceSquared(Vector3 o) { return subtract(o).lengthSquared(); }
    public double distance(Vector3 o) { return Math.sqrt(distanceSquared(o)); }

    public Vector3 tryNormalize(NumericTolerance tol) {
        double len = length();
        if (len == 0.0 || len < tol.absoluteLengthTolerance()) return null;
        return new Vector3(x / len, y / len, z / len);
    }

    public Vector3 normalize(NumericTolerance tol) {
        Vector3 v = tryNormalize(tol);
        if (v == null) throw new IllegalArgumentException("Cannot normalize zero-length Vector3");
        return v;
    }

    public double angleTo(Vector3 o, NumericTolerance tol) {
        double denom = length() * o.length();
        if (denom == 0.0) throw new IllegalArgumentException("angle to zero vector");
        double c = dot(o) / denom;
        return Math.acos(Math.max(-1.0, Math.min(1.0, c)));
    }

    public Vector3 lerp(Vector3 o, double t) {
        if (!Double.isFinite(t)) throw new IllegalArgumentException("t must be finite");
        return new Vector3(x + (o.x - x) * t, y + (o.y - y) * t, z + (o.z - z) * t);
    }

    public boolean approxEquals(Vector3 o, NumericTolerance tol) {
        return Math.abs(x - o.x) <= tol.lengthEpsilon(x, o.x, 0)
            && Math.abs(y - o.y) <= tol.lengthEpsilon(y, o.y, 0)
            && Math.abs(z - o.z) <= tol.lengthEpsilon(z, o.z, 0);
    }

    public double horizontalDistanceSquared() { return x * x + z * z; }
    public double horizontalDistance() { return Math.sqrt(horizontalDistanceSquared()); }
}
