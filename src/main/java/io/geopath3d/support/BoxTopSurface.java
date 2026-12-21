package io.geopath3d.support;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** A horizontal AABB top face expressed as a SupportSurface (backward-compatible default). */
public final class BoxTopSurface implements SupportSurface {
    private final AABB box;

    public BoxTopSurface(AABB box) {
        if (box == null) throw new IllegalArgumentException("box required");
        this.box = box;
    }

    public AABB box() { return box; }
    @Override public AABB bounds() { return box; }
    @Override public Vector3 normalAt(Vector3 p, NumericTolerance tol) { return Vector3.UNIT_Y; }
    @Override public double heightAt(double x, double z) {
        return (x >= box.minX() && x <= box.maxX() && z >= box.minZ() && z <= box.maxZ()) ? box.maxY() : Double.NaN;
    }

    @Override
    public Contact contact(double minX, double maxX, double minZ, double maxZ,
                           double footY, double probe, NumericTolerance tol) {
        double ox = Math.max(0, Math.min(maxX, box.maxX()) - Math.max(minX, box.minX()));
        double oz = Math.max(0, Math.min(maxZ, box.maxZ()) - Math.max(minZ, box.minZ()));
        double area = ox * oz;
        double gap = footY - box.maxY();
        if (area <= 0) return Contact.none(gap);
        // top face must be at or just below feet within probe
        if (gap > probe + tol.lengthEpsilon(footY) || gap < -tol.lengthEpsilon(footY)) {
            return Contact.none(gap);
        }
        return new Contact(true, area, Vector3.UNIT_Y, gap);
    }
}
