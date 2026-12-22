package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationService;
import net.fabricmc.fabric.api.client.rendering.v1.HudRenderCallback;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.render.RenderTickCounter;
import net.minecraft.text.Text;

/**
 * PHASE-18 observation HUD: planning status, expanded nodes, elapsed time, snapshot revision,
 * coverage (loaded/unknown columns). Read-only; never modifies the world or player.
 */
public final class HudOverlay {
    private HudOverlay() {}

    public static void register() {
        HudRenderCallback.EVENT.register(HudOverlay::render);
    }

    private static void render(DrawContext ctx, RenderTickCounter counter) {
        MinecraftClient client = MinecraftClient.getInstance();
        if (client.player == null || client.world == null) return;
        FabricNavigationService.Result res = PathRenderer.current();
        String status = PathRenderer.status();
        String line = "[GeoPath3D] " + status;
        if (res != null) {
            line += " | nodes=" + res.expandedNodes()
                    + " | ms=" + String.format("%.1f", res.elapsedNanos() / 1e6)
                    + " | rev=" + res.snapshotRevision()
                    + " | geo=" + res.geometryValid() + " cov=" + res.coverageComplete();
        }
        ctx.drawTextWithShadow(client.textRenderer, Text.literal(line), 8, 8, 0xFFFFFFFF);
    }
}
