package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.world.ClientWorld;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * PHASE-18 client self-test harness.
 *
 * Enabled only when system property {@code geopath3d.selftest} is set (e.g. "-Dgeopath3d.selftest=1").
 * It runs INSIDE a real running Minecraft client (not a fixture): once the player is in a loaded
 * world, it reads the live ClientWorld through FabricWorldStateSource, collects a small region
 * incrementally on the client thread, plans asynchronously, runs the client-thread acceptance
 * gate, and writes a JSON result to {@code geopath3d.selftest.out} (default selftest.json),
 * then stops the client. This is evidence of real ClientWorld integration, not a substitute for
 * the local unit tests.
 */
public final class ClientSelfTest {
    private static final int MAX_TICKS = 3000; // ticks advance per frame; software GL is slow
    private int ticks;
    private int phase; // 0=wait world, 1=collect, 2=wait plan, 3=done
    private FabricWorldStateSource source;
    private FabricWorldSnapshotService collection;
    private FabricNavigationService service;
    private PlayerState player;
    private Vector3 goal;
    private final java.util.List<Vector3> candidates = new java.util.ArrayList<>();
    private int candidateIndex = 0;
    private int attempts = 0;
    private final AtomicInteger result = new AtomicInteger(-1);
    private long collectStart, collectEnd, planStart, planEnd;
    private int waitWorldTicks;

    public static boolean enabled() { return System.getProperty("geopath3d.selftest") != null; }

    public void tick(MinecraftClient client) {
        if (!enabled() || phase == 3) return;
        ticks++;
        if (ticks > MAX_TICKS) { write("timeout", client, null); phase = 3; client.scheduleStop(); return; }
        if (client.world == null || client.player == null) {
            // The client is launched with quickPlaySingleplayer; it joins the world on its own.
            if (ticks % 100 == 0) progress("waiting-world ticks=" + ticks);
            if (ticks > 900) { write("no-world", client, null); phase = 3; client.scheduleStop(); }
            return;
        }
        waitWorldTicks = 0;
        ClientWorld world = client.world;
        if (phase == 0) {
            // require the player's chunk to be fully loaded before starting
            if (!world.isChunkLoaded((int) Math.floor(client.player.getX()) >> 4,
                    (int) Math.floor(client.player.getZ()) >> 4)) return;
            source = new FabricWorldStateSource(world, true);
            service = new FabricNavigationService();
            player = FabricPlayerStateAdapter.capture(client.player);
            if (!player.groundNavigationEligible()) {
                // The player is still falling in after joining; wait a bit for solid ground.
                waitWorldTicks++;
                if (waitWorldTicks < 200) return;
                write("player-ineligible", client, player);
                phase = 3;
                client.scheduleStop();
                return;
            }
            int px = (int) Math.floor(player.x()), pz = (int) Math.floor(player.z());
            int minX = px - 8, maxX = px + 8, minZ = pz - 8, maxZ = pz + 8;
            int minY = (int) Math.floor(player.y()) - 3, maxY = (int) Math.floor(player.y()) + 4;
            // Candidate goals: walk outward in a few directions; the first one that is standable
            // and reachable wins. The goal must be a real standable position, not the player's own
            // feet level blindly.
            int[][] dirs = {{4,0},{-4,0},{0,4},{0,-4},{3,3},{-3,3},{3,-3},{-3,-3},{6,0},{0,6}};
            candidates.clear();
            for (int[] d : dirs) candidates.add(new Vector3(px + d[0] + 0.5, player.y(), pz + d[1] + 0.5));
            goal = candidates.get(0);
            collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 2048, client.player);
            collectStart = System.nanoTime();
            phase = 1;
            return;
        }
        if (phase == 1) {
            if (!collection.isComplete() && !collection.collectSlice(2048)) return;
            collectEnd = System.nanoTime();
            planStart = System.nanoTime();
            attempts++;
            service.submit(collection, player, goal, 0.5,
                    SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                    .thenAccept(res -> client.execute(() -> {
                        planEnd = System.nanoTime();
                        PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                        var accepted = service.acceptResult(res, client.world, now,
                                service.currentRegionVersion(collection), String.valueOf(client.world.getRegistryKey()));
                        if (!accepted.usable() && candidateIndex + 1 < candidates.size()) {
                            // Try the next candidate goal; report the last attempt.
                            candidateIndex++;
                            goal = candidates.get(candidateIndex);
                            planStart = System.nanoTime();
                            phase = 1;
                            return;
                        }
                        write("accepted", client, accepted);
                        phase = 3;
                        client.scheduleStop();
                    }));
            phase = 2;
            return;
        }
        // phase 2: waiting for the async planner
    }

    private void progress(String msg) {
        String out = System.getProperty("geopath3d.selftest.out", "selftest.json");
        try (FileWriter fw = new FileWriter(out + ".progress", true)) { fw.write(msg + "\n"); } catch (Exception ignored) { }
    }

    private void write(String kind, MinecraftClient client, Object payload) {
        String out = System.getProperty("geopath3d.selftest.out", "selftest.json");
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"ticks\": " + ticks + ",");
            w.println("  \"world\": \"" + (client.world == null ? "" : client.world.getRegistryKey()) + "\",");
            w.println("  \"player\": " + (player == null ? "null" : "{"
                    + "\"x\":" + player.x() + ",\"y\":" + player.y() + ",\"z\":" + player.z()
                    + ",\"onGround\":" + player.onGround() + ",\"inWater\":" + player.inWater()
                    + ",\"flying\":" + player.flying() + ",\"swimming\":" + player.swimming()
                    + ",\"passenger\":" + player.passenger() + "}") + ",");
            w.println("  \"collectMs\": " + (collectEnd > collectStart ? (collectEnd - collectStart) / 1e6 : -1) + ",");
            w.println("  \"planMs\": " + (planEnd > planStart ? (planEnd - planStart) / 1e6 : -1) + ",");
            if (payload instanceof FabricNavigationService.Result r) {
                w.println("  \"status\": \"" + r.status() + "\",");
                w.println("  \"usable\": " + r.usable() + ",");
                w.println("  \"note\": \"" + escape(r.note()) + "\",");
                w.println("  \"expandedNodes\": " + r.expandedNodes() + ",");
                w.println("  \"waypoints\": " + (r.path() == null ? 0 : r.path().waypoints().size()) + ",");
            }
            w.println("  \"attempts\": " + attempts + ",");
            w.println("  \"scannedBlocks\": " + (collection == null ? -1 : collection.scannedBlocks()));
            w.println("}");
        } catch (Exception e) {
            try { Files.writeString(Path.of(out + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
    }

    private static String escape(String s) {
        return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\"");
    }
}
