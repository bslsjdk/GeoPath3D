package io.geopath3d.runtime;

/** Chunk coordinate key (16x16 columns). */
public record ChunkKey(int x, int z) {
    public static ChunkKey ofBlock(int blockX, int blockZ) {
        return new ChunkKey(blockX >> 4, blockZ >> 4);
    }
}
