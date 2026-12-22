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
     * PHASE-19: identity of the world/dimension currently served. The collector compares it on
     * every slice so a world switch cannot mix data from two worlds. Returning null means the
     * source cannot report its identity; callers must cancel on world changes themselves and
     * the acceptance gate still requires reliable chunk versions.
     */
    default Object worldIdentity() { return null; }

    /** PHASE-19: dimension identifier of the world currently served, or null if unknown. */
    default String worldDimension() { return null; }

    /** PHASE-19: a single block change observed in the live world (for corridor-scoped checks). */
    record BlockChange(int x, int y, int z, long version) {}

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

    /** World vertical range (inclusive). */
    int minY();
    int maxY();
}
