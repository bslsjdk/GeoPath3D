package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/** An AABB used as a Shape3D in local coordinates. Zero-size boxes are permitted (query-only). */
public final class BoxShape implements Shape3D {
    private final AABB box;

    public BoxShape(AABB box) {
        if (box == null) throw new IllegalArgumentException("box required");
        this.box = box;
    }
    public AABB box() { return box; }
    @Override public AABB localBounds() { return box; }
    @Override public AABB worldBounds(Transform3D transform) {
        if (transform == null) throw new IllegalArgumentException("transform required");
        // PHASE-28 allocation-free worldBounds: identical math, zero per-corner Vector3/array churn
        // (previously 8 Vector3 + a 9-element array allocated on EVERY bounds query).
        if (isIdentityRotation(transform)) return box.translate(transform.translation());
        double minX = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY, minZ = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, maxZ = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < 8; i++) {
            double lx = (i & 1) == 0 ? box.minX() : box.maxX();
            double ly = (i & 2) == 0 ? box.minY() : box.maxY();
            double lz = (i & 4) == 0 ? box.minZ() : box.maxZ();
            // w = q * l * q^-1 + t (scalar form, avoids allocating 2 Vector3 per corner)
            var q = transform.rotation();
            var t = transform.translation();
            double qx=q.x(), qy=q.y(), qz=q.z(), qw=q.w();
            double nq = Math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
            qw/=nq; qx/=nq; qy/=nq; qz/=nq;
            double tx = 2*(qy*lz - qz*ly), ty = 2*(qz*lx - qx*lz), tz = 2*(qx*ly - qy*lx);
            double wx = lx + qw*tx + (qy*tz - qz*ty) + t.x();
            double wy = ly + qw*ty + (qz*tx - qx*tz) + t.y();
            double wz = lz + qw*tz + (qx*ty - qy*tx) + t.z();
            minX = Math.min(minX, wx); minY = Math.min(minY, wy); minZ = Math.min(minZ, wz);
            maxX = Math.max(maxX, wx); maxY = Math.max(maxY, wy); maxZ = Math.max(maxZ, wz);
        }
        return AABB.of(minX, minY, minZ, maxX, maxY, maxZ);
    }

    private static boolean isIdentityRotation(Transform3D t) {
        var r = t.rotation();
        return r.x() == 0 && r.y() == 0 && r.z() == 0 && (r.w() == 1 || r.w() == -1);
    }
}
