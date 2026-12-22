package io.geopath3d.fabric;

import io.geopath3d.runtime.ChunkInvalidationRules;
import net.minecraft.block.BlockState;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-18/20: invalidation rules and hook-capability tracking for live-world changes.
 *
 * Real Minecraft paths that can change collision data:
 *  - single block update (ClientPlayNetworkHandler.onBlockUpdate);
 *  - multi-block delta (ClientPlayNetworkHandler.onChunkDeltaUpdate);
 *  - FULL chunk-data refresh or new chunk (ClientPlayNetworkHandler.onChunkData); an existing
 *    chunk is reloaded IN PLACE (WorldChunk.loadFromPacket) without any block update packet;
 *  - chunk unload (ClientPlayNetworkHandler.onUnloadChunk);
 *  - chunk load/unload events and world change (Fabric API events registered by the client).
 *
 * Hook capabilities are recorded from the hooks that were REALLY installed:
 *  - the network-handler mixin sets a flag in its static initializer (merged into the target
 *    class, so the flag is set exactly when the mixin was applied);
 *  - the client entrypoint sets the Fabric event flags when it registers the listeners.
 * A partial hook set makes FabricWorldStateSource report unreliable versions and change
 * tracking, so automatic navigation refuses to run instead of trusting a version that could
 * miss a change.
 */
public final class FabricWorldEventHooks {
    private FabricWorldEventHooks() {}

    /** Which client hooks are installed. Only a complete set can prove world consistency. */
    public record HookCapabilities(boolean networkHandlerMixin, boolean chunkEvents,
                                   boolean worldEvents) {
        public static HookCapabilities allInstalled() { return new HookCapabilities(true, true, true); }
        public static HookCapabilities none() { return new HookCapabilities(false, false, false); }
        public boolean complete() { return networkHandlerMixin && chunkEvents && worldEvents; }
        public String missing() {
            StringBuilder sb = new StringBuilder();
            if (!networkHandlerMixin) sb.append("network-handler-mixin ");
            if (!chunkEvents) sb.append("chunk-events ");
            if (!worldEvents) sb.append("world-events ");
            return sb.toString().trim();
        }
    }

    private static volatile boolean networkMixinInstalled;
    private static volatile boolean chunkEventsRegistered;
    private static volatile boolean worldEventsRegistered;

    /** Called from the network-handler mixin's static initializer (merged into the target class). */
    public static void markNetworkHandlerMixinInstalled() { networkMixinInstalled = true; }
    public static void markChunkEventsRegistered() { chunkEventsRegistered = true; }
    public static void markWorldEventsRegistered() { worldEventsRegistered = true; }
    /** Test hook: resets capability flags. Never called by production code. */
    public static void resetCapabilitiesForTesting() {
        networkMixinInstalled = false; chunkEventsRegistered = false; worldEventsRegistered = false;
    }

    public static HookCapabilities capabilities() {
        return new HookCapabilities(networkMixinInstalled, chunkEventsRegistered, worldEventsRegistered);
    }

    /** Called by the client-thread mixin after the world has applied a block update. */
    public static void onBlockChanged(ClientWorld world, BlockPos pos, BlockState oldState, BlockState newState) {
        if (world == null || pos == null) return;
        FabricWorldStateSource src = FabricWorldStateSource.forWorld(world);
        if (src == null) return;
        if (oldState != null && oldState == newState) return;
        boolean neighborhood = ChunkInvalidationRules.needsNeighborhoodInvalidation(
                pos.getX(), pos.getY(), pos.getZ(),
                isNeighborDependent(oldState), isNeighborDependent(newState),
                p -> adjacentToNeighborDependent(world, new BlockPos(p.x(), p.y(), p.z())));
        src.applyBlockChange(pos.getX(), pos.getY(), pos.getZ(), neighborhood);
    }

    /** Called by the client-thread mixin after a full chunk-data packet was applied. */
    public static void onChunkData(ClientWorld world, int chunkX, int chunkZ) {
        if (world == null) return;
        FabricWorldStateSource src = FabricWorldStateSource.forWorld(world);
        if (src != null) src.applyChunkChange(chunkX, chunkZ, "chunk-refresh");
    }

    /** Called by the client-thread mixin after a chunk unload packet removed the chunk. */
    public static void onChunkUnload(ClientWorld world, int chunkX, int chunkZ) {
        if (world == null) return;
        FabricWorldStateSource src = FabricWorldStateSource.forWorld(world);
        if (src != null) src.applyChunkChange(chunkX, chunkZ, "chunk-unload");
    }

    /** Called by the client chunk-load event (chunk already in its slot). */
    public static void onChunkLoad(ClientWorld world, int chunkX, int chunkZ) {
        if (world == null) return;
        FabricWorldStateSource src = FabricWorldStateSource.forWorld(world);
        if (src != null) src.applyChunkChange(chunkX, chunkZ, "chunk-load");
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
