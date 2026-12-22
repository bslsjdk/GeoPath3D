package io.geopath3d.runtime;

import java.util.function.Predicate;

/**
 * PHASE-18: Minecraft-free invalidation rules for block changes.
 *
 * A block change can alter collision shapes beyond its own block position:
 *  - a connecting block (fence, wall, stairs, door, trapdoor, pane, gate, ...) changes shape when
 *    a neighbor changes;
 *  - a block at a chunk border may be the neighbor of a connecting block in the adjacent chunk;
 *  - a plain block next to a connecting block can change that neighbor's shape.
 * When any of these holds we invalidate the 3x3 chunk neighborhood; otherwise only the block's
 * own chunk. The caller supplies the shape-dependence predicate and a neighbor lookup so this
 * stays Minecraft-free and testable.
 */
public final class ChunkInvalidationRules {
    private ChunkInvalidationRules() {}

    public static final int[][] FACE_DIRS = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};

    public static boolean needsNeighborhoodInvalidation(int x, int y, int z,
                                                         boolean oldDependent, boolean newDependent,
                                                         Predicate<BlockPos3> neighborIsDependent) {
        if (oldDependent || newDependent) return true;
        if ((x & 15) == 0 || (x & 15) == 15 || (z & 15) == 0 || (z & 15) == 15) return true;
        for (int[] d : FACE_DIRS) {
            if (neighborIsDependent.test(new BlockPos3(x + d[0], y + d[1], z + d[2]))) return true;
        }
        return false;
    }

    /**
     * PHASE-20: the block region whose collision shapes may change when a block at (x,y,z)
     * changes. A neighbor-dependent shape (fence, wall, stairs, door, trapdoor, pane, gate, ...)
     * only connects along the six face directions (in particular horizontal arms and vertical
     * stacking), so the affected region is the block plus the six face neighbors. A plain block
     * affects only itself.
     */
    public record AffectedRegion(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
        public static AffectedRegion single(int x, int y, int z) {
            return new AffectedRegion(x, y, z, x, y, z);
        }
        public static AffectedRegion around(int x, int y, int z) {
            return new AffectedRegion(x - 1, y - 1, z - 1, x + 1, y + 1, z + 1);
        }
        public boolean contains(int bx, int by, int bz) {
            return bx >= minX && bx <= maxX && by >= minY && by <= maxY && bz >= minZ && bz <= maxZ;
        }
    }

    public static AffectedRegion affectedRegion(int x, int y, int z, boolean neighborhood) {
        return neighborhood ? AffectedRegion.around(x, y, z) : AffectedRegion.single(x, y, z);
    }

    /** Affected chunk coordinates: 3x3 around the block's chunk, or just its own chunk. */
    public static int[][] affectedChunks(int x, int z, boolean neighborhood) {
        int cx = x >> 4, cz = z >> 4;
        if (!neighborhood) return new int[][]{{cx, cz}};
        return new int[][]{
                {cx-1, cz-1}, {cx, cz-1}, {cx+1, cz-1},
                {cx-1, cz},   {cx, cz},   {cx+1, cz},
                {cx-1, cz+1}, {cx, cz+1}, {cx+1, cz+1}};
    }

    public record BlockPos3(int x, int y, int z) {}
}
