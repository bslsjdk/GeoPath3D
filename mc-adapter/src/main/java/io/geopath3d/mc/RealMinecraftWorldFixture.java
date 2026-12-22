package io.geopath3d.mc;

import io.geopath3d.geometry.Shape3D;
import net.minecraft.SharedConstants;
import net.minecraft.core.BlockPos;
import net.minecraft.server.Bootstrap;
import net.minecraft.world.level.BlockGetter;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.entity.BlockEntity;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.material.FluidState;
import net.minecraft.world.level.material.Fluids;
import net.minecraft.world.phys.shapes.CollisionContext;

import java.util.*;

/**
 * A world fixture built from REAL Minecraft BlockStates. Collision shapes come from the real
 * BlockState.getCollisionShape API; chunk load state is explicit. This is not FakeBlocks: every
 * shape is produced by Minecraft's own shape code.
 */
public final class RealMinecraftWorldFixture implements WorldStateSource {
    private static boolean booted;
    public static synchronized void bootstrap() {
        if (!booted) {
            SharedConstants.tryDetectVersion();
            Bootstrap.bootStrap();
            booted = true;
        }
    }

    private final Map<Long, BlockState> blocks = new HashMap<>();
    private final Map<Long, ChunkState> chunkStates = new HashMap<>();
    private final Map<Long, Shape3D> shapeCache = new HashMap<>();
    private long version = 1;
    private final Map<Long, Long> chunkVersions = new HashMap<>();
    private long nextChunkVersion = 1;

    public RealMinecraftWorldFixture() { bootstrap(); }

    private static long key(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }
    private static long ckey(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }

    public RealMinecraftWorldFixture set(int x, int y, int z, BlockState state) {
        blocks.put(key(x, y, z), state);
        shapeCache.remove(key(x, y, z));
        version++;
        bumpChunk(x >> 4, z >> 4);
        // Neighbor-dependent shapes (fences/walls connect, stairs corners, doors) may change in the
        // adjacent chunk; bump the 3x3 chunk neighborhood only for those or for border blocks.
        // A plain stone change in the middle of a chunk must NOT rescan unrelated chunks.
        boolean neighborDependent = isConnecting(state) || (x & 15) == 0 || (x & 15) == 15
                || (z & 15) == 0 || (z & 15) == 15;
        if (neighborDependent) {
            for (int cx = (x >> 4) - 1; cx <= (x >> 4) + 1; cx++)
                for (int cz = (z >> 4) - 1; cz <= (z >> 4) + 1; cz++) bumpChunk(cx, cz);
        }
        return this;
    }
    private void bumpChunk(int cx, int cz) { chunkVersions.put(ckey(cx, cz), nextChunkVersion++); }
    private static boolean isConnecting(net.minecraft.world.level.block.state.BlockState s) {
        return s.getBlock() instanceof net.minecraft.world.level.block.FenceBlock
                || s.getBlock() instanceof net.minecraft.world.level.block.WallBlock
                || s.getBlock() instanceof net.minecraft.world.level.block.CrossCollisionBlock
                || s.getBlock() instanceof net.minecraft.world.level.block.StairBlock
                || s.getBlock() instanceof net.minecraft.world.level.block.DoorBlock
                || s.getBlock() instanceof net.minecraft.world.level.block.TrapDoorBlock;
    }
    public RealMinecraftWorldFixture setLoaded(int blockX, int blockZ) {
        chunkStates.put(ckey(blockX >> 4, blockZ >> 4), ChunkState.LOADED);
        return this;
    }
    public RealMinecraftWorldFixture setChunkState(int blockX, int blockZ, ChunkState s) {
        chunkStates.put(ckey(blockX >> 4, blockZ >> 4), s);
        version++;
        bumpChunk(blockX >> 4, blockZ >> 4);
        return this;
    }
    public RealMinecraftWorldFixture loadRegion(int minX, int minZ, int maxX, int maxZ) {
        for (int cx = minX >> 4; cx <= maxX >> 4; cx++)
            for (int cz = minZ >> 4; cz <= maxZ >> 4; cz++)
                chunkStates.put(ckey(cx, cz), ChunkState.LOADED);
        return this;
    }

    @Override public ChunkState chunkState(int blockX, int blockZ) {
        return chunkStates.getOrDefault(ckey(blockX >> 4, blockZ >> 4), ChunkState.UNLOADED);
    }

    @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) {
        Long k = key(blockX, blockY, blockZ);
        if (shapeCache.containsKey(k)) return shapeCache.get(k);
        BlockState state = blocks.getOrDefault(k, Blocks.AIR.defaultBlockState());
        Shape3D shape = MinecraftVoxelShapeAdapter.shapeAt(new SingleStateLevel(state, blockX, blockY, blockZ),
                new BlockPos(blockX, blockY, blockZ), CollisionContext.empty());
        shapeCache.put(k, shape);
        return shape;
    }

    @Override public long environmentVersion() { return version; }
    @Override public long chunkVersion(int blockX, int blockZ) {
        return chunkVersions.getOrDefault(ckey(blockX >> 4, blockZ >> 4), 0L);
    }
    @Override public boolean reliableChunkVersions() { return true; }
    @Override public int minY() { return -64; }
    @Override public int maxY() { return 319; }

    /** BlockGetter that returns the given state at one position and air elsewhere. */
    public static final class SingleStateLevel implements BlockGetter {
        private final BlockState state;
        private final BlockPos pos;
        public SingleStateLevel(BlockState state, int x, int y, int z) {
            this.state = state; this.pos = new BlockPos(x, y, z);
        }
        @Override public BlockState getBlockState(BlockPos p) { return p.equals(pos) ? state : Blocks.AIR.defaultBlockState(); }
        @Override public FluidState getFluidState(BlockPos p) { return Fluids.EMPTY.defaultFluidState(); }
        @Override public BlockEntity getBlockEntity(BlockPos p) { return null; }
        @Override public int getMinBuildHeight() { return -64; }
        @Override public int getHeight() { return 384; }
    }
}
