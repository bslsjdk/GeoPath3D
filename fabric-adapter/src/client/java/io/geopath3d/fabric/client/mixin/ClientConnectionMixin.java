package io.geopath3d.fabric.client.mixin;

import io.geopath3d.fabric.FabricClientSessionGuard;
import net.minecraft.client.MinecraftClient;
import net.minecraft.network.ClientConnection;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * PHASE-24: observes real client network disconnects via handleDisconnection(). Netty invokes
 * this on its IO thread, so the guard is scheduled onto the Minecraft client thread via
 * client.execute(...), where all player/input/world state access belongs.
 */
@Mixin(ClientConnection.class)
public abstract class ClientConnectionMixin {
    @Inject(method = "handleDisconnection", at = @At("HEAD"))
    private void geopath$onHandleDisconnection(CallbackInfo ci) {
        MinecraftClient client = MinecraftClient.getInstance();
        if (client == null) return;
        client.execute(() -> FabricClientSessionGuard.disconnected("network-disconnect"));
    }
}
