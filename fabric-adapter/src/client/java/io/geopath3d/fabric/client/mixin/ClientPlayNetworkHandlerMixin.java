package io.geopath3d.fabric.client.mixin;

import io.geopath3d.fabric.FabricWorldEventHooks;
import net.minecraft.block.BlockState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayNetworkHandler;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.network.packet.s2c.play.BlockUpdateS2CPacket;
import net.minecraft.network.packet.s2c.play.ChunkDeltaUpdateS2CPacket;
import net.minecraft.util.math.BlockPos;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * PHASE-18: observe single-block and multi-block updates (client thread) so the Fabric adapter
 * can invalidate per-chunk versions with BOTH old and new states. We only record; we never modify
 * the world.
 */
@Mixin(ClientPlayNetworkHandler.class)
public abstract class ClientPlayNetworkHandlerMixin {
    @Inject(method = "onBlockUpdate", at = @At("TAIL"))
    private void geopath$onBlockUpdate(BlockUpdateS2CPacket packet, CallbackInfo ci) {
        MinecraftClient client = net.minecraft.client.MinecraftClient.getInstance();
        ClientWorld world = client == null ? null : client.world;
        if (world == null) return;
        BlockPos pos = packet.getPos();
        // The world has already applied the new state at TAIL; we do not have the old state here,
        // so we conservatively treat every single-block update as neighbor-dependent.
        FabricWorldEventHooks.onBlockChanged(world, pos, null, packet.getState());
    }

    @Inject(method = "onChunkDeltaUpdate", at = @At("TAIL"))
    private void geopath$onChunkDeltaUpdate(ChunkDeltaUpdateS2CPacket packet, CallbackInfo ci) {
        MinecraftClient client = net.minecraft.client.MinecraftClient.getInstance();
        ClientWorld world = client == null ? null : client.world;
        if (world == null) return;
        // Multi-block update: visitUpdates gives every changed position; invalidate each.
        packet.visitUpdates((pos, state) ->
                FabricWorldEventHooks.onBlockChanged(world, pos, null, state));
    }
}
