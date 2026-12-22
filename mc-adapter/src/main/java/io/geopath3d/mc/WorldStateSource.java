package io.geopath3d.mc;

/**
 * Game-side world access used by the snapshot provider. Deliberately independent of concrete
 * Minecraft types so the provider can be exercised with real BlockState fixtures or a live world.
 * The game adapter (Fabric) implements this over ClientLevel/BlockGetter.
 *
 * Load state is explicit: an unloaded chunk is NEVER reported as air/empty.
 */
public interface WorldStateSource {
    enum ChunkState { LOADED, UNLOADED, UPDATING }

    /** Whether the chunk containing the block position is loaded and readable. */
    ChunkState chunkState(int blockX, int blockZ);

    /** Current block collision shape at a loaded position (world-space, multi-box preserved). */
    io.geopath3d.geometry.Shape3D collisionShapeAt(int blockX, int blockY, int blockZ);

    /** Monotonic environment version; bumped on any block/state/chunk change observed. */
    long environmentVersion();

    /** World vertical range (inclusive). */
    int minY();
    int maxY();
}
