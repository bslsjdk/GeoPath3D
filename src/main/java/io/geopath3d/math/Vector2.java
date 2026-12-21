package io.geopath3d.math;

/** Immutable 2D double vector. */
public record Vector2(double x, double y) {
    public static final Vector2 ZERO = new Vector2(0, 0);

    public Vector2 {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            throw new IllegalArgumentException("Vector2 components must be finite");
        }
    }

    public static Vector2 of(double x, double y) { return new Vector2(x, y); }

    public Vector2 add(Vector2 o) { return new Vector2(x + o.x, y + o.y); }
    public Vector2 subtract(Vector2 o) { return new Vector2(x - o.x, y - o.y); }
    public Vector2 scale(double s) { return new Vector2(x * s, y * s); }
    public Vector2 divide(double s) {
        if (s == 0.0 || !Double.isFinite(s)) throw new ArithmeticException("divide by zero or non-finite");
        return new Vector2(x / s, y / s);
    }
    public Vector2 negate() { return new Vector2(-x, -y); }
    public double dot(Vector2 o) { return x * o.x + y * o.y; }
    public double cross(Vector2 o) { return x * o.y - y * o.x; }
    public double lengthSquared() { return x * x + y * y; }
    public double length() { return Math.sqrt(lengthSquared()); }
    public double distanceSquared(Vector2 o) { return subtract(o).lengthSquared(); }
    public double distance(Vector2 o) { return Math.sqrt(distanceSquared(o)); }

    /** Returns null when this vector is zero (or too small to normalize reliably). */
    public Vector2 tryNormalize(NumericTolerance tol) {
        double len = length();
        if (len == 0.0 || len < tol.absoluteLengthTolerance()) return null;
        return new Vector2(x / len, y / len);
    }

    public Vector2 normalize(NumericTolerance tol) {
        Vector2 v = tryNormalize(tol);
        if (v == null) throw new IllegalArgumentException("Cannot normalize zero-length Vector2");
        return v;
    }

    public double angleTo(Vector2 o, NumericTolerance tol) {
        double denom = length() * o.length();
        if (denom == 0.0) throw new IllegalArgumentException("angle to zero vector");
        double c = dot(o) / denom;
        return Math.acos(Math.max(-1.0, Math.min(1.0, c)));
    }

    public Vector2 lerp(Vector2 o, double t) {
        if (!Double.isFinite(t)) throw new IllegalArgumentException("t must be finite");
        return new Vector2(x + (o.x - x) * t, y + (o.y - y) * t);
    }

    public boolean approxEquals(Vector2 o, NumericTolerance tol) {
        return Math.abs(x - o.x) <= tol.lengthEpsilon(x, o.x, 0)
            && Math.abs(y - o.y) <= tol.lengthEpsilon(y, o.y, 0);
    }
}
