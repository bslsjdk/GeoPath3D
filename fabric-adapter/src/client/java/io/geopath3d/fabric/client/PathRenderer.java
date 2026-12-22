package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.PlayerState;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderContext;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import net.minecraft.client.util.math.MatrixStack;
import net.minecraft.util.math.Vec3d;

import java.util.List;

/**
 * PHASE-18 observation-mode path renderer (no world modification, no player control).
 * Draws: path polyline, start/goal markers. Status text is exposed through the HUD overlay
 * (see HudOverlay). Rendering API follows the target 1.21.1 Fabric/Yarn version.
 */
public final class PathRenderer {
    private static volatile FabricNavigationService.Result current;
    private static volatile Path path;
    private static volatile PlayerState player;
    private static volatile String status = "idle";
    private static volatile Vector3 goal;
    private static volatile FabricWorldSnapshotService snapshot;

    private PathRenderer() {}

    public static void setStatus(String s) { status = s; }
    public static void clear() { current = null; path = null; status = "idle"; goal = null; snapshot = null; }

    public static void accept(FabricNavigationService.Result res, PlayerState p, FabricWorldSnapshotService snap) {
        current = res;
        player = p;
        snapshot = snap;
        path = res != null && res.path() != null ? res.path() : null;
        status = res == null ? "no result" : res.status() + ": " + res.note();
    }

    public static String status() { return status; }
    public static FabricNavigationService.Result current() { return current; }
    public static Path path() { return path; }

    public static void render(WorldRenderContext ctx) {
        Path p = path;
        if (p == null || p.waypoints().isEmpty()) return;
        List<Vector3> pts = p.waypoints();
        Vec3d cam = ctx.camera().getPos();
        // WorldRenderEvents.AFTER_TRANSLUCENT: draw in world coordinates relative to the camera.
        MatrixStack ms = ctx.matrixStack();
        ms.push();
        ms.translate(-cam.x, -cam.y, -cam.z);
        VertexConsumer vc = ctx.consumers().getBuffer(RenderLayer.getLines());
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            line(vc, ms, a.x(), a.y() + 0.05, a.z(), b.x(), b.y() + 0.05, b.z(), 0.2f, 0.9f, 1.0f, 0.9f);
        }
        Vector3 first = pts.get(0), last = pts.get(pts.size() - 1);
        marker(vc, ms, first, 0.2f, 1.0f, 0.2f); // start
        marker(vc, ms, last, 1.0f, 0.2f, 0.2f);  // goal
        ms.pop();
    }

    private static void line(VertexConsumer vc, MatrixStack ms, double x1, double y1, double z1,
                             double x2, double y2, double z2, float r, float g, float b, float a) {
        var entry = ms.peek();
        vc.vertex(entry, (float) x1, (float) y1, (float) z1).color(r, g, b, a).normal(entry, 0, 1, 0);
        vc.vertex(entry, (float) x2, (float) y2, (float) z2).color(r, g, b, a).normal(entry, 0, 1, 0);
    }

    private static void marker(VertexConsumer vc, MatrixStack ms, Vector3 p, float r, float g, float b) {
        double s = 0.25;
        double x = p.x(), y = p.y(), z = p.z();
        line(vc, ms, x - s, y, z, x + s, y, z, r, g, b, 1f);
        line(vc, ms, x, y, z - s, x, y, z + s, r, g, b, 1f);
        line(vc, ms, x, y, z, x, y + 1.0, z, r, g, b, 1f);
    }
}
