package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Segment from start to end. Zero-length segments are treated as points. */
public record LineSegment3D(Vector3 start, Vector3 end) {
    public LineSegment3D {
        if (start == null || end == null) throw new IllegalArgumentException("segment endpoints required");
    }
    public Vector3 direction() { return end.subtract(start); }
    public double length() { return start.distance(end); }
    public boolean isPoint() { return length() == 0.0; }
    public Vector3 pointAt(double t) {
        if (!Double.isFinite(t)) throw new IllegalArgumentException("t must be finite");
        return start.lerp(end, t);
    }
    public Vector3 closestPoint(Vector3 p) {
        Vector3 d = direction();
        double len2 = d.lengthSquared();
        if (len2 == 0.0) return start;
        double t = Math.max(0.0, Math.min(1.0, p.subtract(start).dot(d) / len2));
        return start.add(d.scale(t));
    }
    public double distanceToPoint(Vector3 p) { return closestPoint(p).distance(p); }

    /** Closest points between two segments; returns {pointOnThis, pointOnOther}. */
    public Vector3[] closestPoints(LineSegment3D o) {
        Vector3 d1 = end.subtract(start), d2 = o.end.subtract(o.start), r = start.subtract(o.start);
        double a = d1.dot(d1), e = d2.dot(d2), f = d2.dot(r);
        double s, t;
        if (a == 0 && e == 0) return new Vector3[]{start, o.start};
        if (a == 0) { s = 0; t = Math.max(0, Math.min(1, f / e)); }
        else {
            double c = d1.dot(r);
            if (e == 0) { t = 0; s = Math.max(0, Math.min(1, -c / a)); }
            else {
                double b = d1.dot(d2), denom = a * e - b * b;
                s = denom != 0 ? Math.max(0, Math.min(1, (b * f - c * e) / denom)) : 0;
                t = (b * s + f) / e;
                if (t < 0) { t = 0; s = Math.max(0, Math.min(1, -c / a)); }
                else if (t > 1) { t = 1; s = Math.max(0, Math.min(1, (b - c) / a)); }
            }
        }
        return new Vector3[]{start.add(d1.scale(s)), o.start.add(d2.scale(t))};
    }

    public boolean collinearWith(LineSegment3D o, NumericTolerance tol) {
        double scale = Math.max(length(), o.length());
        Vector3 d1 = direction();
        if (d1.length() < tol.absoluteLengthTolerance() || o.direction().length() < tol.absoluteLengthTolerance()) return true;
        Vector3 cross = d1.cross(o.direction());
        if (cross.length() > tol.lengthEpsilon(scale) * scale) return false;
        Vector3 diff = o.start.subtract(start).cross(d1);
        return diff.length() <= tol.lengthEpsilon(scale) * Math.max(1.0, d1.length());
    }
}
