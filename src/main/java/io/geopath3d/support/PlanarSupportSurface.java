package io.geopath3d.support;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.ConvexPolygon;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Support surface from a convex polygon (triangle, quad, arbitrary convex n-gon).
 * The contact area is computed by clipping the polygon to the agent's footprint rectangle
 * (Sutherland-Hodgman in 2D on the polygon's dominant plane), then projecting back to 3D.
 * Beyond clipping, a vertical probe band limits contact to surfaces near the feet.
 */
public final class PlanarSupportSurface implements SupportSurface {
    private final ConvexPolygon polygon;
    private final Vector3 normal;
    private final AABB bounds;

    public PlanarSupportSurface(ConvexPolygon polygon) {
        if (polygon == null || polygon.isDegenerate()) throw new IllegalArgumentException("non-degenerate polygon required");
        this.polygon = polygon;
        Vector3 n = polygon.newellNormal().normalize(NumericTolerance.DEFAULT);
        // Convention: support normal has positive Y (upward); flip if needed.
        if (n.y() < 0) n = n.negate();
        this.normal = n;
        this.bounds = polygon.bounds();
    }

    public ConvexPolygon polygon() { return polygon; }
    public Vector3 normal() { return normal; }

    @Override public AABB bounds() { return bounds; }

    @Override public Vector3 normalAt(Vector3 p, NumericTolerance tol) { return normal; }
    @Override public double heightAt(double x, double z) {
        if (x < bounds.minX() || x > bounds.maxX() || z < bounds.minZ() || z > bounds.maxZ()) return Double.NaN;
        double d = normal.dot(polygon.vertex(0));
        return (d - normal.x() * x - normal.z() * z) / normal.y();
    }

    @Override
    public Contact contact(double minX, double maxX, double minZ, double maxZ,
                           double footY, double probe, NumericTolerance tol) {
        // Clipping plane: dominant normal axis determines projection. For support surfaces
        // (normal mostly +Y) project onto XZ; for steep walls use XY/YZ.
        double ax = Math.abs(normal.x()), ay = Math.abs(normal.y()), az = Math.abs(normal.z());
        // 45° is a legitimate boundary: floating-point noise can make nx slightly exceed ny
        // (e.g. 0.70710678118654760 vs 0.70710678118654750). Use a small tolerance so 45°
        // projects onto XZ while true walls (|nx| >> |ny|) are still rejected.
        double axisTol = 1e-9;
        boolean projectXZ = ay + axisTol >= ax && ay + axisTol >= az;
        if (!projectXZ || normal.y() <= 0) return Contact.none(0);

        // Build 2D polygon points in the projection plane.
        List<Vector2> poly = new java.util.ArrayList<>();
        for (Vector3 v : polygon.vertices()) {
            poly.add(projectXZ ? new Vector2(v.x(), v.z()) : new Vector2(v.x(), v.y()));
        }
        // Clip against footprint rectangle (4 half-planes).
        List<Vector2> clipped = clipRect(poly, minX, maxX, minZ, maxZ);

        if (clipped.size() < 3) return Contact.none(0);

        // Support height must be evaluated at the agent's footprint CENTRE on the plane,
        // not at the average of clipped vertices (which drifts badly near a slope edge).
        // The clipped polygon above is used only to establish that overlap exists.
        double cx = 0.5 * (minX + maxX), cz = 0.5 * (minZ + maxZ);
        double surfaceY = avgYAt(cx, cz);
        double gap = footY - surfaceY;
        // Only surfaces at or just below the feet (within probe) count.
        if (gap > probe + tol.lengthEpsilon(footY) || gap < -tol.lengthEpsilon(footY)) {
            return Contact.none(gap);
        }
        double area = polygonArea(clipped);
        return new Contact(true, area, normal, gap);
    }

    /** For XZ projection, recover y on the plane from (x,z): n·p=d -> y=(d-nx*x-nz*z)/ny. */
    private double avgYAt(double x, double z) {
        double d = normal.dot(polygon.vertex(0));
        return (d - normal.x() * x - normal.z() * z) / normal.y();
    }

    private static List<Vector2> clipRect(List<Vector2> poly, double minU, double maxU, double minV, double maxV) {
        List<Vector2> out = clipHalfPlane(poly, 1, 0, -minU);   // u >= minU
        out = clipHalfPlane(out, -1, 0, maxU);                  // u <= maxU
        out = clipHalfPlane(out, 0, 1, -minV);                  // v >= minV
        out = clipHalfPlane(out, 0, -1, maxV);                  // v <= maxV
        return out;
    }

    /** Clip polygon by a·p + c >= 0. */
    private static List<Vector2> clipHalfPlane(List<Vector2> poly, double a, double b, double c) {
        List<Vector2> out = new java.util.ArrayList<>();
        if (poly.isEmpty()) return out;
        for (int i = 0; i < poly.size(); i++) {
            Vector2 cur = poly.get(i), nxt = poly.get((i + 1) % poly.size());
            double dc = a * cur.x + b * cur.y + c;
            double dn = a * nxt.x + b * nxt.y + c;
            if (dc >= 0) out.add(cur);
            if ((dc < 0 && dn > 0) || (dc > 0 && dn < 0)) {
                double t = dc / (dc - dn);
                out.add(new Vector2(cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y)));
            }
        }
        return out;
    }

    private static double polygonArea(List<Vector2> p) {
        double a = 0;
        for (int i = 0; i < p.size(); i++) {
            Vector2 u = p.get(i), v = p.get((i + 1) % p.size());
            a += u.x * v.y - v.x * u.y;
        }
        return Math.abs(a) * 0.5;
    }

    private record Vector2(double x, double y) {}
}
