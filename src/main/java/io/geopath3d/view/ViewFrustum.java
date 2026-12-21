package io.geopath3d.view;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.OBB;
import io.geopath3d.geometry.Plane3D;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Six-plane view frustum derived from a camera pose and field of view. Planes are stored with
 * normals pointing INWARD, so a point inside has positive signed distance to every plane.
 * Culling uses conservative bounding volumes: a shape may be reported visible when it is
 * borderline, but never culled when it actually intersects.
 */
public final class ViewFrustum {
    private final Plane3D left, right, top, bottom, near, far;
    private final Vector3 eye;

    public ViewFrustum(Plane3D left, Plane3D right, Plane3D top, Plane3D bottom, Plane3D near, Plane3D far, Vector3 eye) {
        this.left = left; this.right = right; this.top = top; this.bottom = bottom;
        this.near = near; this.far = far; this.eye = eye;
    }

    public static ViewFrustum from(CameraPose pose, FieldOfView fov) {
        Vector3 f = pose.forward();
        Vector3 r = pose.direction().right();
        Vector3 u = pose.direction().up();
        Vector3 eye = pose.position();

        // near/far planes
        Vector3 farCenter = eye.add(f.scale(fov.maxDistance()));
        Plane3D nearPlane = Plane3D.fromPointNormal(eye, f);
        Plane3D farPlane = Plane3D.fromPointNormal(farCenter, f.negate());

        double nh = fov.tanHalfVertical() * 0.01;   // near half-height
        double nw = fov.tanHalfHorizontal() * 0.01; // near half-width
        Vector3 nearCenter = eye.add(f.scale(0.01));

        Vector3 topEdge = nearCenter.add(u.scale(nh));
        Vector3 bottomEdge = nearCenter.subtract(u.scale(nh));
        Vector3 rightEdge = nearCenter.add(r.scale(nw));
        Vector3 leftEdge = nearCenter.subtract(r.scale(nw));

        Plane3D topPlane = planeThrough(eye, topEdge, rightEdge, f, u);
        Plane3D bottomPlane = planeThrough(eye, rightEdge, bottomEdge, f, u.negate());
        Plane3D rightPlane = planeThrough(eye, rightEdge, topEdge, f, r);
        Plane3D leftPlane = planeThrough(eye, leftEdge, bottomEdge, f, r.negate());

        return new ViewFrustum(leftPlane, rightPlane, topPlane, bottomPlane, nearPlane, farPlane, eye);
    }

    /** Builds a plane through p0,p1,p2 with the given outward reference, then flips to inward. */
    private static Plane3D planeThrough(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 forward, Vector3 inwardHint) {
        Vector3 n = p1.subtract(p0).cross(p2.subtract(p0));
        if (n.lengthSquared() == 0) n = inwardHint;
        n = n.normalize(io.geopath3d.math.NumericTolerance.DEFAULT);
        // ensure normal points toward the frustum interior
        Vector3 inside = p0.add(forward.scale(1e-3)).add(inwardHint.scale(1e-3));
        if (n.dot(inside.subtract(p0)) < 0) n = n.negate();
        return Plane3D.fromPointNormal(p0, n);
    }

    public List<Plane3D> planes() { return List.of(left, right, top, bottom, near, far); }
    public Vector3 eye() { return eye; }

    /** Signed distance to the closest plane; negative means outside. */
    public double signedDistance(Vector3 p) {
        double min = Double.POSITIVE_INFINITY;
        for (Plane3D plane : planes()) min = Math.min(min, plane.signedDistance(p));
        return min;
    }

    public boolean contains(Vector3 p) { return signedDistance(p) >= 0; }

    /** Sphere visible when its closest point to every plane is still inside. */
    public boolean intersects(Sphere sphere) {
        Vector3 c = sphere.center(io.geopath3d.math.Transform3D.IDENTITY);
        double r = sphere.radius();
        for (Plane3D plane : planes()) if (plane.signedDistance(c) < -r) return false;
        return true;
    }

    /** Conservative AABB test: uses the supporting point of each plane normal. */
    public boolean intersects(AABB box) {
        for (Plane3D plane : planes()) {
            Vector3 n = plane.normal();
            Vector3 support = new Vector3(
                    n.x() >= 0 ? box.maxX() : box.minX(),
                    n.y() >= 0 ? box.maxY() : box.minY(),
                    n.z() >= 0 ? box.maxZ() : box.minZ());
            if (plane.signedDistance(support) < 0) return false;
        }
        return true;
    }

    /** Conservative OBB test via its eight world corners. */
    public boolean intersects(OBB obb) {
        for (Plane3D plane : planes()) {
            double max = Double.NEGATIVE_INFINITY;
            for (Vector3 v : obb.vertices()) max = Math.max(max, plane.signedDistance(v));
            if (max < 0) return false;
        }
        return true;
    }

    /** Generic shape via its world AABB (conservative outer approximation). */
    public boolean intersects(Shape3D shape, io.geopath3d.math.Transform3D transform) {
        return intersects(shape.worldBounds(transform));
    }
}
