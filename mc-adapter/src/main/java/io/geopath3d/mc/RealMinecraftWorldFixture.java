package io.geopath3d.mc;
import io.geopath3d.runtime.WorldStateSource;

import io.geopath3d.geometry.Shape3D;
import net.minecraft.SharedConstants;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.server.Bootstrap;
import net.minecraft.world.level.BlockGetter;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.entity.BlockEntity;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.material.FluidState;
import net.minecraft.world.level.material.Fluids;
import net.minecraft.world.phys.shapes.CollisionContext;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * A world fixture built from REAL Minecraft BlockStates. Collision shapes come from the real
 * BlockState.getCollisionShape API; chunk load state is explicit. This is not FakeBlocks: every
 * shape is produced by Minecraft's own shape code.
 *
 * PHASE-17: the fixture now provides a real multi-block BlockGetter. Neighbor-dependent shapes
 * (fences/walls connecting, stairs corners, doors, fluids) are evaluated with the ACTUAL
 * surrounding block states instead of "everything else is air". SingleStateLevel is kept only as
 * a legacy single-block view for shape-only unit tests.
 */
public final class RealMinecraftWorldFixture implements WorldStateSource {
    private static boolean booted;
    public static synchronized void bootstrap() {
        if (!booted) {
            SharedConstants.tryDetectVersion();
            Bootstrap.bootStrap();
            // Bare Bootstrap has empty block tags, which makes fence/wall connection logic in
            // BlockState.updateShape treat every fence as unconnected. Bind the minimal vanilla
            // tag sets needed for realistic neighbor shapes (real Block objects, real tags).
            bindMinimalTags();
            booted = true;
        }
    }

    private static void bindMinimalTags() {
        var reg = net.minecraft.core.registries.BuiltInRegistries.BLOCK;
        Map<net.minecraft.tags.TagKey<net.minecraft.world.level.block.Block>,
                List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>>> tags = new HashMap<>();
        List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>> woodenFences = new ArrayList<>();
        List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>> fences = new ArrayList<>();
        List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>> walls = new ArrayList<>();
        List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>> woodenStairs = new ArrayList<>();
        List<net.minecraft.core.Holder<net.minecraft.world.level.block.Block>> stairs = new ArrayList<>();
        for (var block : reg) {
            if (block instanceof net.minecraft.world.level.block.FenceBlock) {
                fences.add(reg.wrapAsHolder(block));
                if (block.defaultBlockState().is(net.minecraft.tags.BlockTags.WOODEN_FENCES)
                        || block.defaultBlockState().is(net.minecraft.tags.BlockTags.FENCES)) {
                    woodenFences.add(reg.wrapAsHolder(block));
                }
            } else if (block instanceof net.minecraft.world.level.block.WallBlock) {
                walls.add(reg.wrapAsHolder(block));
            } else if (block instanceof net.minecraft.world.level.block.StairBlock) {
                stairs.add(reg.wrapAsHolder(block));
                woodenStairs.add(reg.wrapAsHolder(block));
            }
        }
        // wooden fences/stair tags are only meaningful for wooden blocks; for shape tests any
        // same-family fence/stairs works. Keep the lists non-empty and consistent.
        if (woodenFences.isEmpty()) woodenFences.addAll(fences);
        if (woodenStairs.isEmpty()) woodenStairs.addAll(stairs);
        tags.put(net.minecraft.tags.BlockTags.FENCES, fences);
        tags.put(net.minecraft.tags.BlockTags.WOODEN_FENCES, woodenFences);
        tags.put(net.minecraft.tags.BlockTags.WALLS, walls);
        tags.put(net.minecraft.tags.BlockTags.STAIRS, stairs);
        tags.put(net.minecraft.tags.BlockTags.WOODEN_STAIRS, woodenStairs);
        reg.bindTags(tags);
    }

    private final Map<Long, BlockState> blocks = new HashMap<>();
    private final Map<Long, ChunkState> chunkStates = new HashMap<>();
    private final Map<Long, Shape3D> shapeCache = new HashMap<>();
    private final Map<Long, Long> chunkVersions = new HashMap<>();
    private long nextChunkVersion = 1;
    private long version = 1;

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
        // Also invalidate cached shapes of the 6 face neighbors and run the game's own
        // neighbor-state update (BlockState.updateShape) so connecting blocks (fences, walls,
        // stairs, gates) get their real connected state, exactly like the game would.
        int[][] dirs = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        for (int[] d : dirs) shapeCache.remove(key(x + d[0], y + d[1], z + d[2]));
        for (int[] d : dirs) {
            int nx = x + d[0], ny = y + d[1], nz = z + d[2];
            Long nk = key(nx, ny, nz);
            BlockState ns = blocks.get(nk);
            if (ns == null) continue;
            Direction dir = Direction.fromDelta(-d[0], -d[1], -d[2]);
            if (dir == null) continue;
            try {
                BlockState updated = ns.updateShape(dir, state, levelAccessor(),
                        new BlockPos(nx, ny, nz), new BlockPos(x, y, z));
                if (updated != null && updated != ns) {
                    blocks.put(nk, updated);
                    shapeCache.remove(nk);
                    version++;
                }
            } catch (RuntimeException ignored) {
                // a shape that needs a full Level cannot update here; it keeps its state
            }
        }
        // Like the game when placing a block: the newly placed block itself derives its state
        // from all neighbours (fence arms, stair corner, wall sides).
        // Doors/trapdoors depend on the full block state (open/half/facing) set by the caller;
        // updateFromNeighbourShapes would replace them with a default shape, so skip those.
        if (!(state.getBlock() instanceof net.minecraft.world.level.block.DoorBlock)
                && !(state.getBlock() instanceof net.minecraft.world.level.block.TrapDoorBlock)) {
            try {
                BlockState selfUpdated = net.minecraft.world.level.block.Block.updateFromNeighbourShapes(
                        state, levelAccessor(), new BlockPos(x, y, z));
                if (selfUpdated != null && selfUpdated != state) {
                    blocks.put(key(x, y, z), selfUpdated);
                    shapeCache.remove(key(x, y, z));
                    version++;
                }
            } catch (RuntimeException ignored) {
                // keep the explicitly provided state
            }
        }
        return this;
    }

    /** Minimal LevelAccessor proxy backed by the fixture map, for BlockState.updateShape. */
    private net.minecraft.world.level.LevelAccessor levelAccessor() {
        return (net.minecraft.world.level.LevelAccessor) java.lang.reflect.Proxy.newProxyInstance(
                RealMinecraftWorldFixture.class.getClassLoader(),
                new Class<?>[]{net.minecraft.world.level.LevelAccessor.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "getBlockState": {
                            BlockPos p = (BlockPos) args[0];
                            return blocks.getOrDefault(key(p.getX(), p.getY(), p.getZ()),
                                    Blocks.AIR.defaultBlockState());
                        }
                        case "getFluidState": {
                            BlockPos p = (BlockPos) args[0];
                            BlockState s = blocks.getOrDefault(key(p.getX(), p.getY(), p.getZ()),
                                    Blocks.AIR.defaultBlockState());
                            return s.getFluidState();
                        }
                        case "isClientSide": return false;
                        case "getMinBuildHeight": return -64;
                        case "getHeight": return 384;
                        case "hasChunk": return true;
                        case "getBlockEntity": return null;
                        case "toString": return "FixtureLevelAccessor";
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == args[0];
                    }
                    Class<?> rt = method.getReturnType();
                    if (rt == boolean.class) return false;
                    if (rt == int.class) return 0;
                    if (rt == long.class) return 0L;
                    if (rt == float.class) return 0f;
                    if (rt == double.class) return 0d;
                    return null;
                });
    }
    private void bumpChunk(int cx, int cz) { chunkVersions.put(ckey(cx, cz), nextChunkVersion++); }
    private static boolean isConnecting(BlockState s) {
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
        // PHASE-17: use the multi-block view so neighbor-dependent shapes are evaluated with the
        // real surrounding block states (fences connect, stairs corners, doors, fluids).
        Shape3D shape = MinecraftVoxelShapeAdapter.shapeAt(new MultiBlockLevel(this),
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

    /** Multi-block BlockGetter backed by the fixture's real BlockState map. */
    public final class MultiBlockLevel implements BlockGetter {
        private final RealMinecraftWorldFixture f;
        public MultiBlockLevel(RealMinecraftWorldFixture f) { this.f = f; }
        @Override public BlockState getBlockState(BlockPos p) {
            return f.blocks.getOrDefault(key(p.getX(), p.getY(), p.getZ()), Blocks.AIR.defaultBlockState());
        }
        @Override public FluidState getFluidState(BlockPos p) {
            BlockState s = getBlockState(p);
            return s.getFluidState();
        }
        @Override public BlockEntity getBlockEntity(BlockPos p) { return null; }
        @Override public int getMinBuildHeight() { return -64; }
        @Override public int getHeight() { return 384; }
    }

    /** Legacy single-block view: returns the given state at one position and air elsewhere. */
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
