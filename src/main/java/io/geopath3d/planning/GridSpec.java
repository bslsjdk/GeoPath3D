package io.geopath3d.planning;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;

/** Regular search grid: origin, per-axis resolution and bounds. The grid is a search tool, not geometry. */
public final class GridSpec {
    private final Vector3 origin;
    private final double resolutionX, resolutionY, resolutionZ;
    private final AABB bounds;

    public GridSpec(Vector3 origin, double resolutionX, double resolutionY, double resolutionZ, AABB bounds) {
        if (origin == null || bounds == null) throw new IllegalArgumentException("origin and bounds required");
        if (!(resolutionX > 0) || !(resolutionY > 0) || !(resolutionZ > 0)
                || !Double.isFinite(resolutionX) || !Double.isFinite(resolutionY) || !Double.isFinite(resolutionZ)) {
            throw new IllegalArgumentException("resolutions must be finite and > 0");
        }
        this.origin = origin; this.resolutionX = resolutionX; this.resolutionY = resolutionY; this.resolutionZ = resolutionZ;
        this.bounds = bounds;
    }

    public static GridSpec uniform(Vector3 origin, double resolution, AABB bounds) {
        return new GridSpec(origin, resolution, resolution, resolution, bounds);
    }

    public Vector3 origin() { return origin; }
    public double resolutionX() { return resolutionX; }
    public double resolutionY() { return resolutionY; }
    public double resolutionZ() { return resolutionZ; }
    public AABB bounds() { return bounds; }

    public Vector3 toWorld(int ix, int iy, int iz) {
        return new Vector3(origin.x() + ix * resolutionX, origin.y() + iy * resolutionY, origin.z() + iz * resolutionZ);
    }

    public int[] toCell(Vector3 p) {
        return new int[]{
                (int) Math.round((p.x() - origin.x()) / resolutionX),
                (int) Math.round((p.y() - origin.y()) / resolutionY),
                (int) Math.round((p.z() - origin.z()) / resolutionZ)};
    }

    public boolean inBounds(int ix, int iy, int iz) {
        Vector3 w = toWorld(ix, iy, iz);
        return bounds.contains(w);
    }
}
