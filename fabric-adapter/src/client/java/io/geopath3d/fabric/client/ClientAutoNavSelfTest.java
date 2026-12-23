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
 *   settle (world quiescent) -> collect -> plan -> accept gate -> USABLE -> start ->
 *   input applied -> real player moves -> waypoint updates -> ARRIVED -> input released.
 * The report records ACTUAL player positions every tick, so "pressed forward" is never confused
 * with "the player moved". Candidate goals are tried in several directions so a random spawn
 * (hill, tree, water) does not make the test meaningless.
 */
public final class ClientAutoNavSelfTest {
    public static boolean enabled() { return System.getProperty("geopath3d.autonav") != null; }

    private int ticks;
    private int phase; // 0=wait world/land, 1=settle, 2=collect, 3=plan, 4=execute, 5=done
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private FabricNavigationExecution execution;
    private PlayerState startPlayer;
    private Vector3 goal;
    private final List<Vector3> candidates = new ArrayList<>();
    private int candidateIndex;
    private final List<double[]> track = new ArrayList<>();
    private final List<String> events = new ArrayList<>();
    private long tCollectStart, tCollect, tPlan, tExecStart, tExecEnd;
    private int waypointSeen;
    private int landWait;
    private long quietSinceVersion = -1;
    private int quietTicks;
    private String finalState = "";
    private double maxDistance = 0;
    private int planAttempts;
    private boolean arenaBuilt;
    private int arenaTicks;
    private int arenaBaseX, arenaBaseY, arenaBaseZ;
    private double centerX, centerY, centerZ;

    public void tick(MinecraftClient client) {
        if (!enabled() || phase == 5) return;
        ticks++;
        if (ticks > 6000) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) {
            if (ticks % 100 == 0) progress("waiting-world");
            if (ticks > 900) finish(client, "no-world");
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
                    if (landWait > 300) finish(client, "player-ineligible");
                    return;
                }
                if (!arenaBuilt) {
                    buildArena(client, ps);
                    arenaTicks = 0;
                    return;
                }
                arenaTicks++;
                if (arenaTicks < 25) return;
                boolean atCenter = Math.hypot(player.getX() - centerX, player.getZ() - centerZ) < 0.6;
                boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
                if ((!atCenter || !stationary) && arenaTicks < 300) return;
                source = new FabricWorldStateSource(world);
                service = new FabricNavigationService();
                execution = new FabricNavigationExecution();
                startPlayer = FabricPlayerStateAdapter.capture(player);
                int px = arenaBaseX, pz = arenaBaseZ;
                int[][] dirs = {{4,0},{-4,0},{0,4},{0,-4},{3,3},{-3,3},{3,-3},{-3,-3}};
                candidates.clear();
                for (int[] d : dirs) candidates.add(new Vector3(centerX + d[0], centerY, centerZ + d[1]));
                goal = candidates.get(0);
                phase = 1;
                return;
            }
            if (phase == 1) {
                // Wait until the world has been quiescent (no block/chunk version bumps) for a
                // while, so the collection/plan window is not polluted by join-time updates.
                long v = source.environmentVersion();
                if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
                quietTicks++;
                if (quietTicks < 25) return;
                events.add("world quiet after " + quietTicks + " ticks");
                beginCollect(client, player);
                return;
            }
            if (phase == 2) {
                if (!collection.collectSlice(2048)) {
                    if (collection.inconsistency() != null) {
                        events.add("collection invalidated: " + collection.inconsistency() + "; restarting");
                        beginCollect(client, player);
                    }
                    return;
                }
                tCollect = System.nanoTime();
                events.add("collected " + collection.scannedBlocks() + " blocks in "
                        + (tCollect - tCollectStart) / 1e6 + "ms");
                phase = 3;
                submitPlan(client);
                return;
            }
            if (phase == 3) {
                return; // waiting for the async planner
            }
            if (phase == 4) {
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
                    if (finalState.equals("STALE") || finalState.equals("FAILED")) {
                        // execution ended without arrival; still a meaningful recorded outcome
                    }
                    finish(client, finalState);
                }
                return;
            }
        } catch (Throwable t) {
            events.add("error: " + t);
            finish(client, "error:" + t);
        }
    }

    /**
     * PHASE-20: deterministic fixture. The random world spawn can be inside terrain or next to
     * a tree, making every candidate goal GOAL_BLOCKED/NO_PATH. Build the same 13x13 stone
     * platform the acceptance harness uses and teleport the real player to its centre; the
     * walk itself still uses only the normal input adapter (no teleport after start).
     */
    private void buildArena(MinecraftClient client, PlayerState ps) {
        int cx = (int) Math.floor(ps.x()), cy = (int) Math.floor(ps.y()), cz = (int) Math.floor(ps.z());
        arenaBaseX = cx;
        arenaBaseY = cy;
        arenaBaseZ = cz;
        centerX = arenaBaseX + 0.5;
        centerY = arenaBaseY;
        centerZ = arenaBaseZ + 0.5;
        if (client.getServer() != null) {
            var server = client.getServer();
            server.execute(() -> {
                var w = server.getOverworld();
                if (w == null) return;
                server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
                var stone = net.minecraft.block.Blocks.STONE.getDefaultState();
                var air = net.minecraft.block.Blocks.AIR.getDefaultState();
                for (int dx = -6; dx <= 6; dx++)
                    for (int dz = -6; dz <= 6; dz++) {
                        for (int dy = 0; dy <= 5; dy++)
                            w.setBlockState(new net.minecraft.util.math.BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), air);
                        w.setBlockState(new net.minecraft.util.math.BlockPos(arenaBaseX + dx, arenaBaseY - 1, arenaBaseZ + dz), stone);
                        for (int dy = -2; dy >= -4; dy--)
                            w.setBlockState(new net.minecraft.util.math.BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), stone);
                    }
                var sp = server.getPlayerManager().getPlayer(client.player.getUuid());
                if (sp != null) sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f);
            });
        }
        arenaBuilt = true;
    }

    private void beginCollect(MinecraftClient client, ClientPlayerEntity player) {
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        int minX = px - 8, maxX = px + 10, minZ = pz - 8, maxZ = pz + 8;
        int minY = (int) Math.floor(ps.y()) - 3, maxY = (int) Math.floor(ps.y()) + 4;
        collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 2048, player);
        tCollectStart = System.nanoTime();
        phase = 2;
    }

    private void submitPlan(MinecraftClient client) {
        PlayerState ps = startPlayer;
        long reqId = service.newRequestId();
        planAttempts++;
        long t0 = System.nanoTime();
        service.submit(collection, ps, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (client.world == null || client.player == null) { finish(client, "world-gone"); return; }
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    var accepted = service.acceptResult(res, client.world, now,
                            service.currentRegionVersion(collection), String.valueOf(client.world.getRegistryKey()));
                    events.add("plan#" + planAttempts + " " + (System.nanoTime() - t0) / 1e6 + "ms -> "
                            + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        // try another candidate goal if available; re-collect is not needed
                        if (candidateIndex + 1 < candidates.size()) {
                            candidateIndex++;
                            goal = candidates.get(candidateIndex);
                            submitPlan(client);
                        } else {
                            finish(client, "not-usable:" + accepted.status());
                        }
                        return;
                    }
                    tPlan = System.nanoTime();
                    boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, service.currentRegionVersion(collection), collection.coverage(),
                            collection.contentRevision());
                    events.add("start=" + started + " " + execution.status());
                    if (!started) { finish(client, "start-rejected"); return; }
                    tExecStart = System.nanoTime();
                    phase = 4;
                    waypointSeen = execution.currentWaypointIndex();
                    track.add(new double[]{ticks, client.player.getX(), client.player.getY(), client.player.getZ()});
                }));
    }

    private void finish(MinecraftClient client, String kind) {
        if (phase == 5) return;
        phase = 5;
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
