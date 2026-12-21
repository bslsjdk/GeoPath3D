package io.geopath3d.geometry;

import io.geopath3d.math.Matrix3;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/** Oriented bounding box: center, half extents and an orthonormal orientation. */
public final class OBB implements Shape3D {
    private final Vector3 center;
    private final Vector3 halfExtents;
    private final Quaternion orientation;

    public OBB(Vector3 center, Vector3 halfExtents, Quaternion orientation) {
        if (center == null || halfExtents == null || orientation == null) throw new IllegalArgumentException("OBB arguments required");
        if (halfExtents.x() < 0 || halfExtents.y() < 0 || halfExtents.z() < 0) throw new IllegalArgumentException("half extents must be >= 0");
        Quaternion q = orientation.normalize();
        this.center = center;
        this.halfExtents = halfExtents;
        this.orientation = q;
    }

    public static OBB fromAABB(AABB box) {
        return new OBB(box.center(), box.halfExtents(), Quaternion.IDENTITY);
    }

    public Vector3 center() { return center; }
    public Vector3 halfExtents() { return halfExtents; }
    public Quaternion orientation() { return orientation; }
    public Vector3[] axes() {
        Matrix3 m = orientation.toMatrix();
        return new Vector3[]{m.column(0), m.column(1), m.column(2)};
    }
    public Vector3[] vertices() {
        Vector3[] ax = axes();
        Vector3[] out = new Vector3[8];
        int i = 0;
        for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) for (int sz = -1; sz <= 1; sz += 2) {
            out[i++] = center
                    .add(ax[0].scale(sx * halfExtents.x()))
                    .add(ax[1].scale(sy * halfExtents.y()))
                    .add(ax[2].scale(sz * halfExtents.z()));
        }
        return out;
    }
    public boolean contains(Vector3 p) {
        Vector3 local = orientation.inverse().rotate(p.subtract(center));
        return Math.abs(local.x()) <= halfExtents.x() && Math.abs(local.y()) <= halfExtents.y() && Math.abs(local.z()) <= halfExtents.z();
    }
    @Override public AABB localBounds() {
        return AABB.of(-halfExtents.x(), -halfExtents.y(), -halfExtents.z(), halfExtents.x(), halfExtents.y(), halfExtents.z());
    }
    @Override public AABB worldBounds(Transform3D transform) {
        // Compose: world center = T(local center), world orientation = T.rotation * orientation
        Vector3 wc = transform.transformPoint(center);
        Quaternion wq = transform.rotation().multiply(orientation);
        Matrix3 m = wq.toMatrix();
        double ex = Math.abs(m.m00()) * halfExtents.x() + Math.abs(m.m01()) * halfExtents.y() + Math.abs(m.m02()) * halfExtents.z();
        double ey = Math.abs(m.m10()) * halfExtents.x() + Math.abs(m.m11()) * halfExtents.y() + Math.abs(m.m12()) * halfExtents.z();
        double ez = Math.abs(m.m20()) * halfExtents.x() + Math.abs(m.m21()) * halfExtents.y() + Math.abs(m.m22()) * halfExtents.z();
        return AABB.of(wc.x() - ex, wc.y() - ey, wc.z() - ez, wc.x() + ex, wc.y() + ey, wc.z() + ez);
    }
    public OBB rotate(Quaternion q) { return new OBB(center, halfExtents, q.multiply(orientation)); }
    public OBB translate(Vector3 t) { return new OBB(center.add(t), halfExtents, orientation); }
    public boolean isOrthonormal(NumericTolerance tol) { return orientation.toMatrix().isOrthonormal(tol); }
    public AABB toAABB() { return worldBounds(Transform3D.IDENTITY); }
}
