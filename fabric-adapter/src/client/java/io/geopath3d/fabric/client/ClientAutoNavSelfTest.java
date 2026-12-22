package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-19 real-client auto-navigation self-test (-Dgeopath3d.autonav=1).
 *
 * Runs inside the real Minecraft 1.21.1 Fabric client:
 *   collect -> plan -> accept gate -> USABLE -> start -> input applied -> real player moves ->
 *   waypoint updates -> ARRIVED -> input released.
 * The report records ACTUAL player positions every tick, so "pressed forward" is never confused
 * with "the player moved".
 */
public final class ClientAutoNavSelfTest {
    public static boolean enabled() { return System.getProperty("geopath3d.autonav") != null; }

    private int ticks;
    private int phase; // 0=wait world/land, 1=collect, 2=plan, 3=execute, 4=done
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private FabricNavigationExecution execution;
    private PlayerState startPlayer;
    private Vector3 goal;
    private final List<double[]> track = new ArrayList<>();
    private final List<String> events = new ArrayList<>();
    private long tCollect, tPlan, tExecStart, tExecEnd;
    private int attempts;
    private int waypointSeen;
    private int landWait;
    private String finalState = "";
    private double maxDistance = 0;

    public void tick(MinecraftClient client) {
        if (!enabled() || phase == 4) return;
        ticks++;
        if (client.world == null || client.player == null) {
            if (ticks % 100 == 0) progress("waiting-world");
            if (ticks > 900) { finish(client, "no-world"); }
            return;
        }
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        try {
            if (phase == 0) {
                if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                        (int) Math.floor(player.getZ()) >> 4)) return;
                PlayerState ps = FabricPlayerStateAdapter.capture(player);
                if (!ps.groundNavigationEligible()) {
                    landWait++;
                    if (landWait > 200) { finish(client, "player-ineligible"); }
                    return;
                }
                source = new FabricWorldStateSource(world, true);
                service = new FabricNavigationService();
                execution = new FabricNavigationExecution();
                startPlayer = ps;
                int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
                int margin = 4;
                goal = new Vector3(px + 4.5, ps.y(), pz + 0.5);
                int minX = px - 6, maxX = px + 10, minZ = pz - 6, maxZ = pz + 6;
                int minY = (int) Math.floor(ps.y()) - 3, maxY = (int) Math.floor(ps.y()) + 4;
                collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 2048, player);
                tCollect = System.nanoTime();
                phase = 1;
                return;
            }
            if (phase == 1) {
                if (!collection.collectSlice(2048)) {
                    if (!collection.isConsistent()) {
                        events.add("collection inconsistent: " + collection.inconsistency());
                        finish(client, "inconsistent");
                    }
                    return;
                }
                events.add("collected " + collection.scannedBlocks() + " blocks in "
                        + (System.nanoTime() - tCollect) / 1e6 + "ms");
                tPlan = System.nanoTime();
                long reqId = service.newRequestId();
                service.submit(collection, startPlayer, goal, 0.5,
                        SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                        .thenAccept(res -> client.execute(() -> {
                            if (client.world == null || client.player == null) { finish(client, "world-gone"); return; }
                            PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                            var accepted = service.acceptResult(res, client.world, now,
                                    service.currentRegionVersion(collection), String.valueOf(client.world.getRegistryKey()));
                            events.add("plan " + (System.nanoTime() - tPlan) / 1e6 + "ms -> " + accepted.status()
                                    + " (" + accepted.note() + ")");
                            if (!accepted.usable()) { finish(client, "not-usable:" + accepted.status()); return; }
                            boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                                    source, service.currentRegionVersion(collection), collection.coverage(),
                                    collection.contentRevision());
                            events.add("start=" + started + " " + execution.status());
                            if (!started) { finish(client, "start-rejected"); return; }
                            tExecStart = System.nanoTime();
                            phase = 3;
                            track.add(new double[]{0, client.player.getX(), client.player.getY(), client.player.getZ()});
                        }));
                phase = 2;
                return;
            }
            if (phase == 2) return; // waiting for async plan
            if (phase == 3) {
                boolean active = execution.tick(player, world);
                track.add(new double[]{ticks, player.getX(), player.getY(), player.getZ()});
                int wp = execution.currentWaypointIndex();
                if (wp != waypointSeen) { waypointSeen = wp; events.add("waypoint -> " + wp + " at t=" + ticks); }
                double dx = player.getX() - startPlayer.x(), dz = player.getZ() - startPlayer.z();
                maxDistance = Math.max(maxDistance, Math.hypot(dx, dz));
                if (!active) {
                    tExecEnd = System.nanoTime();
                    finalState = execution.state().name();
                    events.add("ended " + finalState + ": " + execution.status());
                    finish(client, finalState);
                }
                return;
            }
        } catch (Throwable t) {
            events.add("error: " + t);
            finish(client, "error:" + t);
        }
    }

    private void finish(MinecraftClient client, String kind) {
        if (phase == 4) return;
        phase = 4;
        if (execution != null) execution.release();
        write(kind, client);
        client.scheduleStop();
    }

    private void progress(String msg) {
        String out = System.getProperty("geopath3d.autonav.out", "autonav.json");
        try (FileWriter fw = new FileWriter(out + ".progress", true)) { fw.write(msg + "\n"); } catch (Exception ignored) { }
    }

    private void write(String kind, MinecraftClient client) {
        String out = System.getProperty("geopath3d.autonav.out", "autonav.json");
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"ticks\": " + ticks + ",");
            w.println("  \"world\": \"" + (client.world == null ? "" : client.world.getRegistryKey()) + "\",");
            if (startPlayer != null) {
                w.println("  \"start\": [" + startPlayer.x() + "," + startPlayer.y() + "," + startPlayer.z() + "],");
            }
            if (client.player != null) {
                w.println("  \"end\": [" + client.player.getX() + "," + client.player.getY() + "," + client.player.getZ() + "],");
            }
            if (goal != null) w.println("  \"goal\": [" + goal.x() + "," + goal.y() + "," + goal.z() + "],");
            w.println("  \"maxDisplacement\": " + maxDistance + ",");
            w.println("  \"execMs\": " + (tExecEnd > tExecStart ? (tExecEnd - tExecStart) / 1e6 : -1) + ",");
            w.println("  \"events\": [");
            for (int i = 0; i < events.size(); i++) {
                w.println("    \"" + escape(events.get(i)) + "\"" + (i + 1 < events.size() ? "," : ""));
            }
            w.println("  ],");
            w.println("  \"track\": [");
            for (int i = 0; i < track.size(); i++) {
                double[] p = track.get(i);
                w.println("    [" + (long) p[0] + "," + p[1] + "," + p[2] + "," + p[3] + "]" + (i + 1 < track.size() ? "," : ""));
            }
            w.println("  ]");
            w.println("}");
        } catch (Exception e) {
            try { java.nio.file.Files.writeString(java.nio.file.Path.of(out + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
    }

    private static String escape(String s) {
        return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\"");
    }
}
