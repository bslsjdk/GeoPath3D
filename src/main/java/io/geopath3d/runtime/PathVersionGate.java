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

        // Any version change must be explained by complete change records. A chunk lifecycle
        // change (load/unload/replacement/full refresh) is a version change too.
        List<ChunkKey> changedChunks = new java.util.ArrayList<>();
        for (var e : before.chunks().entrySet()) {
            var b = after.chunks().get(e.getKey());
            if (b.version() != e.getValue().version()
                    || b.lifecycle() != e.getValue().lifecycle()) changedChunks.add(e.getKey());
        }
        if (changedChunks.isEmpty()) return Decision.ok();
        if (!changeTrackingComplete || changes == null)
            return Decision.stale("path chunk version changed (no complete change records)");
        if (changes.isEmpty())
            return Decision.stale("path chunk version changed but no change records explain it");
        // Every changed path chunk must be explained by at least one complete change record
        // whose affected region overlaps that chunk column; an unrelated record elsewhere does
        // not explain a missing/changed chunk version (conservative stale).
        for (ChunkKey chunk : changedChunks) {
            int minX = chunk.x() * 16, maxX = minX + 15;
            int minZ = chunk.z() * 16, maxZ = minZ + 15;
            boolean explained = false;
            for (WorldStateSource.BlockChange c : changes) {
                if (c == null) continue;
                if (c.maxX() >= minX && c.minX() <= maxX
                        && c.maxZ() >= minZ && c.minZ() <= maxZ) {
                    explained = true;
                    break;
                }
            }
            if (!explained)
                return Decision.stale("path chunk version changed but no change records explain it: "
                        + chunk);
        }

        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (Vector3 p : waypoints) { minY = Math.min(minY, p.y()); maxY = Math.max(maxY, p.y()); }
        for (WorldStateSource.BlockChange c : changes) {
            // A chunk-level change covers the whole column; a neighbor-dependent change covers
            // the block and its neighbors. Use the AFFECTED region, never only the original
            // coordinate, so a fence/wall shape changing inside the corridor is not missed just
            // because the block that triggered it sits outside the corridor.
            if (c.maxY() + 1 < minY - verticalMargin || c.minY() > maxY + verticalMargin + 1) continue;
            double dist = distanceToRegion(waypoints, c.minX(), c.minZ(),
                    c.maxX() + 1, c.maxZ() + 1);
            if (dist <= corridorMargin)
                return Decision.stale("block changed in path corridor at " + c.x() + "," + c.y() + "," + c.z()
                        + " affected=[" + c.minX() + ".." + c.maxX() + "," + c.minY() + ".." + c.maxY()
                        + "," + c.minZ() + ".." + c.maxZ() + "] kind=" + c.kind());
        }
        return Decision.ok();
    }

    /** Horizontal distance between the path polyline and an axis-aligned x/z rectangle. */
    public static double distanceToRegion(List<Vector3> pts, double minX, double minZ,
                                          double maxX, double maxZ) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            // sample the segment densely enough: block cells are >= 1 wide, so 8 samples per block
            double len = Math.hypot(b.x() - a.x(), b.z() - a.z());
            int n = Math.max(1, (int) Math.ceil(len * 8));
            for (int k = 0; k <= n; k++) {
                double t = (double) k / n;
                double x = a.x() + (b.x() - a.x()) * t;
                double z = a.z() + (b.z() - a.z()) * t;
                double dx = x < minX ? minX - x : (x > maxX ? x - maxX : 0);
                double dz = z < minZ ? minZ - z : (z > maxZ ? z - maxZ : 0);
                double d = Math.hypot(dx, dz);
                if (d < best) best = d;
            }
        }
        return best;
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
