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
        // exact AABB of the rotated box corners
        Vector3[] corners = {
                new Vector3(box.minX(), box.minY(), box.minZ()),
                new Vector3(box.minX(), box.minY(), box.maxZ()),
                new Vector3(box.minX(), box.maxY(), box.minZ()),
                new Vector3(box.minX(), box.maxY(), box.maxZ()),
                new Vector3(box.maxX(), box.minY(), box.minZ()),
                new Vector3(box.maxX(), box.minY(), box.maxZ()),
                new Vector3(box.maxX(), box.maxY(), box.minZ()),
                new Vector3(box.maxX(), box.maxY(), box.maxZ())};
        double minX = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY, minZ = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, maxZ = Double.NEGATIVE_INFINITY;
        for (Vector3 c : corners) {
            Vector3 w = transform.transformPoint(c);
            minX = Math.min(minX, w.x()); minY = Math.min(minY, w.y()); minZ = Math.min(minZ, w.z());
            maxX = Math.max(maxX, w.x()); maxY = Math.max(maxY, w.y()); maxZ = Math.max(maxZ, w.z());
        }
        return AABB.of(minX, minY, minZ, maxX, maxY, maxZ);
    }
}
