package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Triangle with three finite vertices. Zero-area triangles are allowed but have no usable normal. */
public final class Triangle3D {
    private final Vector3 a, b, c;

    public Triangle3D(Vector3 a, Vector3 b, Vector3 c) {
        if (a == null || b == null || c == null) throw new IllegalArgumentException("triangle vertices required");
        this.a = a; this.b = b; this.c = c;
    }
    public Vector3 a() { return a; }
    public Vector3 b() { return b; }
    public Vector3 c() { return c; }
    public Vector3 rawNormal() { return b.subtract(a).cross(c.subtract(a)); }
    public double area() { return rawNormal().length() * 0.5; }
    public boolean isDegenerate(NumericTolerance tol) {
        double scale = Math.max(a.distance(b), Math.max(b.distance(c), c.distance(a)));
        return area() <= tol.areaEpsilon(scale);
    }
    public Vector3 normal(NumericTolerance tol) {
        Vector3 n = rawNormal().tryNormalize(tol);
        if (n == null || isDegenerate(tol)) throw new IllegalStateException("Degenerate triangle has no normal");
        return n;
    }
    public Plane3D plane(NumericTolerance tol) { return Plane3D.fromPointNormal(a, normal(tol)); }
    public AABB bounds() {
        return new AABB(
                new Vector3(Math.min(a.x(), Math.min(b.x(), c.x())), Math.min(a.y(), Math.min(b.y(), c.y())), Math.min(a.z(), Math.min(b.z(), c.z()))),
                new Vector3(Math.max(a.x(), Math.max(b.x(), c.x())), Math.max(a.y(), Math.max(b.y(), c.y())), Math.max(a.z(), Math.max(b.z(), c.z()))));
    }
    public Vector3 closestPoint(Vector3 p) {
        // Ericson, Real-Time Collision Detection: closest point on triangle
        Vector3 ab = b.subtract(a), ac = c.subtract(a), ap = p.subtract(a);
        double d1 = ab.dot(ap), d2 = ac.dot(ap);
        if (d1 <= 0 && d2 <= 0) return a;
        Vector3 bp = p.subtract(b);
        double d3 = ab.dot(bp), d4 = ac.dot(bp);
        if (d3 >= 0 && d4 <= d3) return b;
        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) { double v = d1 / (d1 - d3); return a.add(ab.scale(v)); }
        Vector3 cp = p.subtract(c);
        double d5 = ab.dot(cp), d6 = ac.dot(cp);
        if (d6 >= 0 && d5 <= d6) return c;
        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) { double w = d2 / (d2 - d6); return a.add(ac.scale(w)); }
        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
            double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return b.add(c.subtract(b).scale(w));
        }
        double denom = 1.0 / (va + vb + vc);
        double v = vb * denom, w = vc * denom;
        return a.add(ab.scale(v)).add(ac.scale(w));
    }
    public double distanceToPoint(Vector3 p) { return closestPoint(p).distance(p); }
}
