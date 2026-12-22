package io.geopath3d.fabric;

import net.minecraft.block.BlockState;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-18: invalidation rules for live-world block changes.
 *
 * The Fabric adapter cannot hook every packet through the public Fabric API, so it relies on a
 * mixin into {@code ClientPlayNetworkHandler.onBlockUpdate} and
 * {@code ClientPlayNetworkHandler.onChunkDeltaUpdate} (single and multi-block updates), plus
 * chunk load/unload events and the world-change event. Those hooks call
 * {@link #onBlockChanged(ClientWorld, BlockPos, BlockState, BlockState)} with BOTH the old and
 * the new state.
 *
 * Invalidation is conservative for neighbor-dependent shapes: a change to a connecting block
 * (fence, wall, stairs, door, trapdoor, pane, gate, ...) OR any change next to a connecting block
 * bumps the 3x3 chunk neighborhood, because a fence's arm lives in the fence's own chunk while
 * its connection depends on the neighbor's block. A plain stone change in the middle of a chunk
 * bumps only that chunk.
 *
 * Only when these hooks are installed does FabricWorldStateSource report reliableChunkVersions.
 */
public final class FabricWorldEventHooks {
    private FabricWorldEventHooks() {}

    /** Called by the client-thread mixin after the world has applied a block update. */
    public static void onBlockChanged(ClientWorld world, BlockPos pos, BlockState oldState, BlockState newState) {
        if (world == null || pos == null) return;
        FabricWorldStateSource src = FabricWorldStateSource.forWorld(world);
        if (src == null) return;
        if (oldState != newState) src.recordBlockChange(pos.getX(), pos.getY(), pos.getZ());
        boolean neighborhood = io.geopath3d.runtime.ChunkInvalidationRules.needsNeighborhoodInvalidation(
                pos.getX(), pos.getY(), pos.getZ(),
                isNeighborDependent(oldState), isNeighborDependent(newState),
                p -> adjacentToNeighborDependent(world, new BlockPos(p.x(), p.y(), p.z())));
        for (int[] c : io.geopath3d.runtime.ChunkInvalidationRules.affectedChunks(
                pos.getX(), pos.getZ(), neighborhood)) {
            src.bumpChunk(c[0] << 4, c[1] << 4);
        }
    }

    private static boolean atChunkBorder(BlockPos pos) {
        return (pos.getX() & 15) == 0 || (pos.getX() & 15) == 15
                || (pos.getZ() & 15) == 0 || (pos.getZ() & 15) == 15;
    }

    private static boolean isNeighborDependent(BlockState s) {
        if (s == null) return false;
        var b = s.getBlock();
        return b instanceof net.minecraft.block.FenceBlock
                || b instanceof net.minecraft.block.WallBlock
                || b instanceof net.minecraft.block.StairsBlock
                || b instanceof net.minecraft.block.DoorBlock
                || b instanceof net.minecraft.block.TrapdoorBlock
                || b instanceof net.minecraft.block.PaneBlock
                || b instanceof net.minecraft.block.FenceGateBlock
                || b instanceof net.minecraft.block.PressurePlateBlock
                || b instanceof net.minecraft.block.RedstoneWireBlock
                || b instanceof net.minecraft.block.VineBlock;
    }

    private static boolean adjacentToNeighborDependent(ClientWorld world, BlockPos pos) {
        int[][] dirs = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        for (int[] d : dirs) {
            BlockPos n = pos.add(d[0], d[1], d[2]);
            if (n.getY() < world.getBottomY() || n.getY() >= world.getBottomY() + world.getHeight()) continue;
            if (world.isChunkLoaded(n.getX() >> 4, n.getZ() >> 4)
                    && isNeighborDependent(world.getBlockState(n))) return true;
        }
        return false;
    }
}
