package io.geopath3d.runtime;

/**
 * Game-side world access used by the snapshot provider. Deliberately independent of concrete
 * Minecraft types so the provider can be exercised with real BlockState fixtures or a live world.
 * The game adapter (Fabric) implements this over ClientLevel/BlockGetter.
 *
 * Load state is explicit: an unloaded chunk is NEVER reported as air/empty.
 *
 * PHASE-17: per-chunk versions are the primary cache-invalidation mechanism. A source that cannot
 * provide reliable per-chunk versions must return {@link #reliableChunkVersions()} = false, in
 * which case the provider falls back to conservative global-version invalidation (rescan every
 * cached chunk when the global version changes). Never silently keep stale cache.
 */
public interface WorldStateSource {
    enum ChunkState { LOADED, UNLOADED, UPDATING }

    /** Whether the chunk containing the block position is loaded and readable. */
    ChunkState chunkState(int blockX, int blockZ);

    /** Current block collision shape at a loaded position (world-space, multi-box preserved). */
    io.geopath3d.geometry.Shape3D collisionShapeAt(int blockX, int blockY, int blockZ);

    /**
     * PHASE-22: movement-relevant surface properties at a loaded block position (slipperiness,
     * velocity/jump multipliers). Returning null or {@link io.geopath3d.environment.SurfaceProperties#UNKNOWN}
     * means the properties are unknown; the core then refuses actions instead of assuming a
     * default friction. Sources that cannot provide them keep the default (unknown).
     */
    default io.geopath3d.environment.SurfaceProperties surfacePropertiesAt(int blockX, int blockY, int blockZ) {
        return null;
    }

    /** Monotonic environment version; bumped on any block/state/chunk change observed. */
    long environmentVersion();

    /**
     * Monotonic per-chunk version. MUST change whenever any block in the chunk (or any block whose
     * state affects a shape in this chunk, e.g. a fence neighbor across a chunk border) changes.
     * The provider compares this to decide which chunks to rescan.
     */
    long chunkVersion(int blockX, int blockZ);

    /** True if {@link #chunkVersion} is reliable; false forces conservative global invalidation. */
    default boolean reliableChunkVersions() { return false; }

    /**
     * PHASE-20: chunk lifecycle/replacement version. Bumped whenever the chunk object is loaded,
     * unloaded, replaced or refreshed by a full chunk-data packet (even when its block content
     * ends up identical). Together with {@link #chunkVersion} and {@link #chunkState} it covers
     * every way a chunk's collision data can change.
     */
    default long chunkLifecycleVersion(int blockX, int blockZ) { return 0L; }

    /**
     * PHASE-19: identity of the world/dimension currently served. The collector compares it on
     * every slice so a world switch cannot mix data from two worlds. Returning null means the
     * source cannot report its identity; callers must cancel on world changes themselves and
     * the acceptance gate still requires reliable chunk versions.
     */
    default Object worldIdentity() { return null; }

    /** PHASE-19: dimension identifier of the world currently served, or null if unknown. */
    default String worldDimension() { return null; }

    /**
     * PHASE-19/20: a single world change observed in the live world, expressed as the region of
     * block positions whose collision shapes may have changed. For a plain block edit that is the
     * block itself; for a neighbor-dependent shape (fence, wall, stairs, ...) or a change next to
     * one it is the block plus its neighbors; for a chunk refresh/unload/load it is the whole
     * chunk column. The original block coordinate is kept for diagnostics.
     */
    record BlockChange(int x, int y, int z,
                       int minX, int minY, int minZ, int maxX, int maxY, int maxZ,
                       long version, String kind) {
        /** Compatibility constructor: a plain single-block change with no affected neighbors. */
        public BlockChange(int x, int y, int z, long version) {
            this(x, y, z, x, y, z, x, y, z, version, "block");
        }
        public boolean regionCovers(int bx, int by, int bz) {
            return bx >= minX && bx <= maxX && by >= minY && by <= maxY && bz >= minZ && bz <= maxZ;
        }
    }

    /**
     * PHASE-20: an explicit change batch covering the version range (fromVersion, toVersion].
     * {@code complete} is false when the source cannot prove every relevant collision change in
     * that range was recorded (history truncated, version jump, world switch, missing hooks).
     */
    record ChangeRange(long fromVersion, long toVersion, java.util.List<BlockChange> changes,
                       boolean complete, String note) {
        public static ChangeRange incomplete(long fromVersion, long toVersion, String note) {
            return new ChangeRange(fromVersion, toVersion, java.util.List.of(), false, note);
        }
    }

    /**
     * PHASE-19: true when this source records block-change positions and can answer
     * {@link #changesSince(long)} completely for the requested range. When false, any version
     * change must be treated as relevant (conservative stale).
     */
    default boolean supportsChangeTracking() { return false; }

    /**
     * PHASE-19: all block changes with version > sinceEnvironmentVersion, or null when the
     * source cannot answer completely (e.g. history was evicted). A non-null empty list means
     * "no block changes in the range" (chunk state changes are still checked separately).
     */
    default java.util.List<BlockChange> changesSince(long sinceEnvironmentVersion) { return null; }

    /**
     * PHASE-20: complete change information for the version range (sinceVersion, current].
     * The default derives a range from {@link #changesSince(long)}; a null list becomes an
     * incomplete range so callers can never mistake "unavailable" for "no changes".
     */
    default ChangeRange changesBetween(long sinceVersion) {
        java.util.List<BlockChange> list = changesSince(sinceVersion);
        long now = environmentVersion();
        if (list == null) return ChangeRange.incomplete(sinceVersion, now, "change history unavailable");
        return new ChangeRange(sinceVersion, now, java.util.List.copyOf(list), true, "");
    }

    /** World vertical range (inclusive). */
    int minY();
    int maxY();
}
