package io.geopath3d.planning;

import io.geopath3d.math.Vector3;

/** Heuristic functions for grid search. */
public final class Heuristics {
    private Heuristics() {}

    public static double euclidean(Vector3 a, Vector3 b) { return a.distance(b); }

    /** 3D octile distance (26-neighbor grid with Euclidean edge costs); admissible and consistent. */
    public static double octile(Vector3 a, Vector3 b, GridSpec grid) {
        double dx = Math.abs(a.x() - b.x()) / grid.resolutionX();
        double dy = Math.abs(a.y() - b.y()) / grid.resolutionY();
        double dz = Math.abs(a.z() - b.z()) / grid.resolutionZ();
        double[] d = {dx, dy, dz};
        java.util.Arrays.sort(d);
        // sorted ascending: d[0] <= d[1] <= d[2]
        double d3 = d[0], d2 = d[1] - d[0], d1 = d[2] - d[1];
        // account for anisotropic resolution: cost of axis steps uses resolution; this is an approximation when resolutions differ
        double rx = grid.resolutionX(), ry = grid.resolutionY(), rz = grid.resolutionZ();
        double minRes = Math.min(rx, Math.min(ry, rz));
        double maxRes = Math.max(rx, Math.max(ry, rz));
        if (Math.abs(rx - ry) > 1e-12 || Math.abs(ry - rz) > 1e-12) {
            return a.distance(b); // fall back to Euclidean for anisotropic grids
        }
        return d1 * minRes + d2 * Math.sqrt(2.0) * minRes + d3 * Math.sqrt(3.0) * minRes;
    }
}
