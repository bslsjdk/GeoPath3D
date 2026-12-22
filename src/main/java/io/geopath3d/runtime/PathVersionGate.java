package io.geopath3d.runtime;

import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * PHASE-19: decides whether a live-world version change actually affects a planned path.
 *
 * A path is only invalidated when the change could alter the geometry the path relies on:
 *  - the world identity or dimension changed;
 *  - a chunk the path crosses changed load state (unloaded/updating) or is missing;
 *  - chunk versions are unreliable, or the source cannot report change positions;
 *  - a block changed inside the path corridor (horizontal distance to the polyline within
 *    margin and y within the path's vertical span expanded by verticalMargin);
 *  - the chunk changed version but no change record explains it (conservative stale).
 *
 * A block change outside the corridor (e.g. a chunk loading far away, a block edited elsewhere
 * in the same chunk) does not invalidate the path. This keeps execution alive in a live world
 * while still stopping on anything that can affect the path.
 */
public final class PathVersionGate {
    public record Decision(boolean stale, String reason) {
        public static Decision ok() { return new Decision(false, ""); }
        public static Decision stale(String reason) { return new Decision(true, reason); }
    }

    private PathVersionGate() {}

    public static Decision evaluate(RegionVersion before, RegionVersion after,
                                    List<WorldStateSource.BlockChange> changes,
                                    boolean changeTrackingComplete,
                                    List<Vector3> waypoints, double corridorMargin,
                                    double verticalMargin) {
        if (before == null || after == null) return Decision.stale("region version unavailable");
        if (!before.reliable() || !after.reliable())
            return Decision.stale("chunk versions unreliable; cannot prove consistency");
        if (!java.util.Objects.equals(before.worldToken(), after.worldToken()))
            return Decision.stale("world changed");
        if (!java.util.Objects.equals(before.dimension(), after.dimension()))
            return Decision.stale("dimension changed");
        if (before.chunks().isEmpty() || waypoints == null || waypoints.size() < 2)
            return Decision.stale("missing region or path");

        // Chunk state changes are always relevant.
        for (var e : before.chunks().entrySet()) {
            var b = after.chunks().get(e.getKey());
            if (b == null) return Decision.stale("path chunk missing: " + e.getKey());
            if (b.state() != e.getValue().state())
                return Decision.stale("path chunk state changed: " + e.getKey());
        }

        // Any version change must be explained by complete change records.
        boolean versionChanged = false;
        for (var e : before.chunks().entrySet()) {
            var b = after.chunks().get(e.getKey());
            if (b.version() != e.getValue().version()) { versionChanged = true; break; }
        }
        if (!versionChanged) return Decision.ok();
        if (!changeTrackingComplete || changes == null)
            return Decision.stale("path chunk version changed (no complete change records)");

        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (Vector3 p : waypoints) { minY = Math.min(minY, p.y()); maxY = Math.max(maxY, p.y()); }
        for (WorldStateSource.BlockChange c : changes) {
            if (c.y() < minY - verticalMargin - 1 || c.y() > maxY + verticalMargin + 1) continue;
            if (distanceToPath(waypoints, c.x() + 0.5, c.z() + 0.5) <= corridorMargin + 0.5)
                return Decision.stale("block changed in path corridor at " + c.x() + "," + c.y() + "," + c.z());
        }
        return Decision.ok();
    }

    /** Horizontal distance from a point to the path polyline (x,z only). */
    public static double distanceToPath(List<Vector3> pts, double x, double z) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            double abx = b.x() - a.x(), abz = b.z() - a.z();
            double len2 = abx * abx + abz * abz;
            double t = len2 == 0 ? 0 : ((x - a.x()) * abx + (z - a.z()) * abz) / len2;
            t = Math.max(0, Math.min(1, t));
            double px = a.x() + abx * t, pz = a.z() + abz * t;
            double d = Math.hypot(x - px, z - pz);
            if (d < best) best = d;
        }
        return best;
    }
}
