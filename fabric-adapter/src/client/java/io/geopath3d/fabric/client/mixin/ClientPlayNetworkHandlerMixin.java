package io.geopath3d.fabric.client.mixin;

import io.geopath3d.fabric.FabricWorldEventHooks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayNetworkHandler;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.network.packet.s2c.play.BlockUpdateS2CPacket;
import net.minecraft.network.packet.s2c.play.ChunkDataS2CPacket;
import net.minecraft.network.packet.s2c.play.ChunkDeltaUpdateS2CPacket;
import net.minecraft.network.packet.s2c.play.UnloadChunkS2CPacket;
import net.minecraft.util.math.BlockPos;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * PHASE-18/20: observe every client packet that can change collision data, so the Fabric
 * adapter can invalidate per-chunk versions:
 *  - single-block update and multi-block delta (with both old and new states);
 *  - full chunk-data refresh (an existing chunk is reloaded in place, no block updates);
 *  - chunk unload (the chunk is gone before the TAIL).
 * We only record; we never modify the world.
 *
 * The static initializer is merged into the target class by Mixin; it marks the hook as really
 * installed so the version source can refuse to claim reliability when the mixin is missing.
 */
@Mixin(ClientPlayNetworkHandler.class)
public abstract class ClientPlayNetworkHandlerMixin {
    static {
        FabricWorldEventHooks.markNetworkHandlerMixinInstalled();
    }

    @Inject(method = "onBlockUpdate", at = @At("TAIL"))
    private void geopath$onBlockUpdate(BlockUpdateS2CPacket packet, CallbackInfo ci) {
        ClientWorld world = currentWorld();
        if (world == null) return;
        BlockPos pos = packet.getPos();
        // The world has already applied the new state at TAIL; we do not have the old state here,
        // so we conservatively treat every single-block update as neighbor-dependent.
        FabricWorldEventHooks.onBlockChanged(world, pos, null, packet.getState());
    }

    @Inject(method = "onChunkDeltaUpdate", at = @At("TAIL"))
    private void geopath$onChunkDeltaUpdate(ChunkDeltaUpdateS2CPacket packet, CallbackInfo ci) {
        ClientWorld world = currentWorld();
        if (world == null) return;
        packet.visitUpdates((pos, state) ->
                FabricWorldEventHooks.onBlockChanged(world, pos, null, state));
    }

    @Inject(method = "onChunkData", at = @At("TAIL"))
    private void geopath$onChunkData(ChunkDataS2CPacket packet, CallbackInfo ci) {
        ClientWorld world = currentWorld();
        if (world == null) return;
        FabricWorldEventHooks.onChunkData(world, packet.getChunkX(), packet.getChunkZ());
    }

    @Inject(method = "onUnloadChunk", at = @At("TAIL"))
    private void geopath$onUnloadChunk(UnloadChunkS2CPacket packet, CallbackInfo ci) {
        ClientWorld world = currentWorld();
        if (world == null) return;
        FabricWorldEventHooks.onChunkUnload(world, packet.pos().x, packet.pos().z);
    }

    private static ClientWorld currentWorld() {
        MinecraftClient client = MinecraftClient.getInstance();
        return client == null ? null : client.world;
    }
}
