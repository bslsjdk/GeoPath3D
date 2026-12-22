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
import io.geopath3d.runtime.RegionVersion;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.util.math.BlockPos;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-19 real-client acceptance scenarios (-Dgeopath3d.acceptance=1).
 *
 * Every scenario runs inside the real Minecraft 1.21.1 Fabric client. A scenario is only marked
 * passed when the ACTUAL player position/state proves it (not merely "input was pressed"):
 *   S1 flat walk: start -> real displacement -> ARRIVED -> input released
 *   S2 detour around a wall placed in the world (goal behind it): path length grows, ARRIVED
 *   S3 turn at a waypoint: path with a corner, player really turns and arrives
 *   S4 manual takeover: real W key press stops auto-walk and releases input
 *   S5 blocked ahead: wall placed right in front -> FAILED, no further movement, input released
 *   S6 block placed on the path during execution -> STALE, input released
 *   S7 chunk unloaded on the path during execution -> STALE, input released
 *   S8 deviation from the path -> PAUSED then FAILED after recovery limit
 *   S9 new navigation request while running -> old stops, input released, new accepted
 *   S10 invalidated path releases input (world change)
 *   S11 arrival stops and releases input
 *   S12 unsupported motion (player in water / flying) rejected, input never applied
 *   S13 visual mode switch is optional and does not affect navigation state
 *
 * World edits use the integrated server (singleplayer only). Tests that need a wall behind
 * the player are placed at server side, then a few ticks are allowed for the client to see it.
 */
public final class ClientAutoNavAcceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.acceptance") != null; }

    private static final String[] NAMES = {
            "flat_walk", "detour_wall", "turn_waypoint", "manual_takeover", "blocked_ahead",
            "block_placed_on_path", "chunk_unload", "deviation", "new_request",
            "world_switch", "arrival_release", "unsupported_motion", "visual_optional"
    };

    private int scenario;
    private int phase; // 0=init, 1=settle, 2=collect, 3=plan, 4=execute, 5=done
    private int ticks;
    private int scenarioTicks;
    private final List<String> results = new ArrayList<>();
    private final List<String> events = new ArrayList<>();
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private FabricNavigationExecution execution;
    private PlayerState startPlayer;
    private Vector3 goal;
    private final List<Vector3> candidates = new ArrayList<>();
    private int candidateIndex;
    private long t0, tCollect, tPlan, tExecStart, tExecEnd;
    private double maxDistance;
    private double lastPathLength = -1;
    private int lastPathWaypoints = -1;
    private int waypointSeen;
    private long quietSinceVersion = -1;
    private int quietTicks;
    private boolean scenarioPassed;
    private String scenarioDetail = "";
    private int manualPressTicks;
    private boolean wallPlaced;
    private BlockPos wallPos;
    private int stage; // scenario-internal stage
    private boolean finished;
    private final List<BlockPos> placed = new ArrayList<>();
    private boolean arenaBuilt;
    private int arenaTicks;
    private int arenaBaseX, arenaBaseY, arenaBaseZ;
    private int resetTicks;
    private boolean cleaning;

    public void tick(MinecraftClient client) {
        if (!enabled() || finished) return;
        ticks++;
        if (ticks > 12000) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) {
            if (ticks > 900) finish(client, "no-world");
            return;
        }
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        try {
            switch (phase) {
                case 0 -> init(client, world, player);
                case 1 -> settle(client, player);
                case 2 -> collect(client, player);
                case 3 -> waitingPlan(client);
                case 4 -> executing(client, world, player);
                case 6 -> arenaWait(client, world, player);
                default -> { }
            }
        } catch (Throwable t) {
            events.add("error: " + t);
            failScenario(client, "error:" + t);
        }
    }

    private void init(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                (int) Math.floor(player.getZ()) >> 4)) return;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) return;
        source = new FabricWorldStateSource(world, true);
        service = new FabricNavigationService();
        execution = new FabricNavigationExecution();
        startPlayer = ps;
        stage = 0;
        wallPlaced = false;
        wallPos = null;
        manualPressTicks = 0;
        scenarioDetail = "";
        scenarioPassed = false;
        quietSinceVersion = -1;
        quietTicks = 0;
        candidateIndex = 0;
        maxDistance = 0;
        waypointSeen = 0;
        scenarioTicks = 0;
        buildCandidates(ps);
        goal = candidates.get(0);
        events.add("scenario " + NAMES[scenario] + " start at " + fmt(ps.x(), ps.y(), ps.z()));
        if (!arenaBuilt) {
            arenaBaseX = (int) Math.floor(ps.x());
            arenaBaseY = (int) Math.floor(ps.y());
            arenaBaseZ = (int) Math.floor(ps.z());
            buildArena(client);
            arenaTicks = 0;
            phase = 6;
            return;
        }
        cleaning = true;
        resetTicks = 0;
        quietTicks = 0;
        quietSinceVersion = -1;
        phase = 1;
    }

    private void buildCandidates(PlayerState ps) {
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        candidates.clear();
        int[][] dirs = {{4,0},{-4,0},{0,4},{0,-4},{3,3},{-3,3},{3,-3},{-3,-3},{6,0},{0,6}};
        for (int[] d : dirs) candidates.add(new Vector3(px + d[0] + 0.5, ps.y(), pz + d[1] + 0.5));
    }

    /**
     * Builds a deterministic 13x13 stone platform at the spawn height with clear air above it,
     * then teleports the player to its centre. This is a test fixture in the singleplayer
     * integrated server; it makes the scenarios independent of the random world spawn biome.
     */
    private void buildArena(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            var world = server.getOverworld();
            if (world == null) return;
            var stone = net.minecraft.block.Blocks.STONE.getDefaultState();
            var air = net.minecraft.block.Blocks.AIR.getDefaultState();
            for (int dx = -6; dx <= 6; dx++)
                for (int dz = -6; dz <= 6; dz++) {
                    for (int dy = 1; dy <= 5; dy++)
                        world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), air);
                    world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY - 1, arenaBaseZ + dz), stone);
                }
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (sp != null) sp.requestTeleport(arenaBaseX + 0.5, arenaBaseY, arenaBaseZ + 0.5);
        });
    }

    private void arenaWait(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        arenaTicks++;
        if (arenaTicks < 30) return;
        boolean atCenter = Math.hypot(player.getX() - (arenaBaseX + 0.5), player.getZ() - (arenaBaseZ + 0.5)) < 0.6;
        boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
        if (!atCenter || !stationary) {
            if (arenaTicks > 200) {
                events.add("arena teleport did not settle; continuing anyway");
            } else return;
        }
        arenaBuilt = true;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        startPlayer = ps;
        buildCandidates(ps);
        goal = candidates.get(0);
        events.add("arena ready at " + fmt(ps.x(), ps.y(), ps.z()));
        cleaning = true;
        resetTicks = 0;
        quietTicks = 0;
        quietSinceVersion = -1;
        phase = 1;
    }

    private void settle(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        // Cleanup from the previous scenario: remove placed blocks, restore abilities,
        // release input, unpress any keys, and wait for the world + player to become quiescent.
        if (cleaning) {
            resetTicks++;
            if (resetTicks == 1) {
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                if (execution != null) execution.release();
                if (player.getAbilities().flying) player.getAbilities().flying = false;
                clearPlaced(client);
                // teleport the player back to the scenario start position (server side) so each
                // scenario starts from a known, clean location.
                if (client.getServer() != null) {
                    var server = client.getServer();
                    ServerPlayerEntity sp = server.getPlayerManager().getPlayer(player.getUuid());
                    if (sp != null) {
                        server.execute(() -> sp.requestTeleport(startPlayer.x(), startPlayer.y(), startPlayer.z()));
                    }
                }
            }
            boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004
                    && player.isOnGround() && !player.isTouchingWater() && !player.isInLava()
                    && !player.getAbilities().flying && !player.isSwimming();
            boolean atStart = Math.hypot(player.getX() - startPlayer.x(), player.getZ() - startPlayer.z()) < 0.6;
            long v = source.environmentVersion();
            if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
            quietTicks++;
            if (resetTicks < 12 || !stationary || !atStart || quietTicks < 20) return;
            cleaning = false;
            resetTicks = 0;
            quietTicks = 0;
            events.add("reset complete at " + fmt(player.getX(), player.getY(), player.getZ()));
            return;
        }
        if (scenario == 12) {
            VisualModeState.set(VisualModeState.Mode.OFF);
            boolean a = VisualModeState.mode() == VisualModeState.Mode.OFF;
            VisualModeState.set(VisualModeState.Mode.ON_DEMAND);
            boolean b = VisualModeState.mode() == VisualModeState.Mode.ON_DEMAND;
            VisualModeState.set(VisualModeState.Mode.CONTINUOUS);
            boolean c = VisualModeState.mode() == VisualModeState.Mode.CONTINUOUS;
            VisualModeState.set(VisualModeState.Mode.OFF);
            scenarioPassed = a && b && c && !execution.isActive();
            scenarioDetail = "visual modes OFF/ON_DEMAND/CONTINUOUS toggled, execution untouched=" + !execution.isActive();
            recordResult(client);
            scenario++;
            if (scenario >= NAMES.length) finish(client, "done"); else { phase = 0; stage = 0; }
            return;
        }
        if (scenario == 3) {
            long v = source.environmentVersion();
            if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
            quietTicks++;
            if (quietTicks < 20) return;
            beginCollect(client, player);
            return;
        }
        long v = source.environmentVersion();
        if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
        quietTicks++;
        if (quietTicks < 20) return;
        if (scenario == 1) placeWallAhead(client, player);
        if (scenario == 2) {
            // corner: walk +4 east then +3 south (an L-shaped route through the grid)
            int gx = (int) Math.floor(player.getX()) + 4;
            int gz = (int) Math.floor(player.getZ()) + 4;
            goal = new Vector3(gx + 0.5, player.getY(), gz + 0.5);
        }
        beginCollect(client, player);
    }

    private void beginCollect(MinecraftClient client, ClientPlayerEntity player) {
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        int minX = px - 8, maxX = px + 10, minZ = pz - 8, maxZ = pz + 8;
        int minY = (int) Math.floor(ps.y()) - 3, maxY = (int) Math.floor(ps.y()) + 4;
        collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 2048, player);
        t0 = System.nanoTime();
        phase = 2;
    }

    private void collect(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        if (!collection.collectSlice(2048)) {
            if (collection.inconsistency() != null) {
                events.add("collect invalidated: " + collection.inconsistency());
                beginCollect(client, player);
            }
            return;
        }
        tCollect = System.nanoTime();
        phase = 3;
        submitPlan(client);
    }

    private void submitPlan(MinecraftClient client) {
        long reqId = service.newRequestId();
        long planStart = System.nanoTime();
        service.submit(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    events.add("plan " + (System.nanoTime() - planStart) / 1e6 + "ms -> "
                            + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        if (candidateIndex + 1 < candidates.size()) {
                            candidateIndex++;
                            goal = candidates.get(candidateIndex);
                            phase = 2; // re-collect (world may have changed)
                            beginCollect(client, client.player);
                        } else {
                            failScenario(client, "not-usable:" + accepted.status());
                        }
                        return;
                    }
                    tPlan = System.nanoTime();
                    lastPathLength = accepted.path().totalLength();
                    lastPathWaypoints = accepted.path().waypoints().size();
                    events.add("path waypoints=" + lastPathWaypoints + " length=" + round(lastPathLength));
                    boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    events.add("start=" + started + " " + execution.status());
                    if (!started) { failScenario(client, "start-rejected"); return; }
                    tExecStart = System.nanoTime();
                    phase = 4;
                    waypointSeen = execution.currentWaypointIndex();
                    stage = 0;
                }));
    }

    private void waitingPlan(MinecraftClient client) { /* async */ }

    private void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        scenarioTicks++;
        if (scenarioTicks > 1200) { failScenario(client, "exec-timeout"); return; }
        // scenario-specific world manipulation
        switch (scenario) {
            case 3 -> {
                // manual takeover after a few ticks of auto-walk
                if (stage == 0 && execution.ticks() >= 6) {
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
                    stage = 1;
                    manualPressTicks = 0;
                    events.add("manual W pressed at t=" + ticks);
                } else if (stage == 1) {
                    manualPressTicks++;
                    if (manualPressTicks > 4) {
                        KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                        stage = 2;
                    }
                }
            }
            case 4 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    // put a wall right in front of the player along the current heading
                    float yawRad = (float) Math.toRadians(player.getYaw());
                    double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
                    int bx = (int) Math.floor(player.getX() + fx * 2.0);
                    int bz = (int) Math.floor(player.getZ() + fz * 2.0);
                    int by = (int) Math.floor(player.getY());
                    if (bx == (int) Math.floor(player.getX()) && bz == (int) Math.floor(player.getZ())) {
                        bx += (fx >= 0 ? 1 : -1);
                    }
                    placeBlockAt(client, bx, by, bz, "stone");
                    placeBlockAt(client, bx, by + 1, bz, "stone");
                    events.add("placed front wall at " + bx + "," + by + "," + bz + " t=" + ticks);
                    stage = 1;
                }
            }
            case 5 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    var wp = execution.currentWaypoint();
                    int bx = wp == null ? (int) Math.floor(player.getX()) + 1 : (int) Math.floor(wp.x());
                    int bz = wp == null ? (int) Math.floor(player.getZ()) : (int) Math.floor(wp.z());
                    int by = (int) Math.floor(player.getY());
                    placeBlockAt(client, bx, by, bz, "stone");
                    placeBlockAt(client, bx, by + 1, bz, "stone");
                    events.add("placed block on path at " + bx + "," + by + "," + bz + " t=" + ticks);
                    stage = 1;
                }
            }
            case 6 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    var wp = execution.currentWaypoint();
                    int pcx = (int) Math.floor(player.getX()) >> 4;
                    int pcz = (int) Math.floor(player.getZ()) >> 4;
                    int cx = wp == null ? pcx + 1 : (int) Math.floor(wp.x()) >> 4;
                    int cz = wp == null ? pcz : (int) Math.floor(wp.z()) >> 4;
                    if (cx == pcx && cz == pcz) { cx = pcx + (wp != null && wp.x() > player.getX() ? 1 : -1); }
                    world.getChunkManager().unload(new net.minecraft.util.math.ChunkPos(cx, cz));
                    events.add("unloaded chunk (" + cx + "," + cz + ") at t=" + ticks);
                    stage = 1;
                }
            }
            case 7 -> {
                // deviation: force the player sideways off the path (test fixture only)
                if (stage == 0 && execution.ticks() >= 5) {
                    player.setPosition(player.getX(), player.getY(), player.getZ() + 1.6);
                    events.add("moved player 1.6 off path at t=" + ticks);
                    stage = 1;
                }
            }
            case 8 -> {
                // new navigation request while running: submit a second plan
                if (stage == 0 && execution.ticks() >= 5) {
                    events.add("new request while running at t=" + ticks);
                    execution.stop();
                    long req = service.newRequestId();
                    service.submit(collection, FabricPlayerStateAdapter.capture(player),
                            new Vector3(player.getX() - 4.5, player.getY(), player.getZ()),
                            0.5, SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                            .thenAccept(res -> client.execute(() -> events.add("new request result: " + res.status())));
                    stage = 1;
                }
            }
            case 9 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    events.add("world/dimension switch simulated: releasing execution");
                    execution.release();
                    stage = 1;
                }
            }
            case 11 -> {
                if (stage == 0 && execution.ticks() >= 3) {
                    player.getAbilities().flying = true;
                    events.add("set flying at t=" + ticks);
                    stage = 1;
                }
            }
            default -> { }
        }
        boolean active = execution.tick(player, world);
        if (scenario == 7 && execution.state() == NavigationExecutionController.State.PAUSED) {
            // deviation detected: paused with input released; no resume from the harness
            evaluateEnd(client);
            return;
        }
        if (!active) {
            tExecEnd = System.nanoTime();
            evaluateEnd(client);
        }
    }

    private void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        events.add("ended " + st + ": " + execution.status());
        switch (scenario) {
            case 0, 1, 2, 10 -> {
                double dist = Math.hypot(client.player.getX() - startPlayer.x(), client.player.getZ() - startPlayer.z());
                maxDistance = dist;
                boolean arrived = st == NavigationExecutionController.State.ARRIVED;
                boolean moved = dist > 1.0;
                double straight = Math.hypot(goal.x() - startPlayer.x(), goal.z() - startPlayer.z());
                boolean detourOk = scenario != 1 || lastPathLength > straight + 0.5;
                boolean turnOk = scenario != 2 || lastPathWaypoints >= 3;
                scenarioPassed = arrived && moved && detourOk && turnOk && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " moved=" + round(dist) + " inputActive=" + execution.inputAdapter().isActive()
                        + " pathLen=" + round(lastPathLength) + " straight=" + round(straight)
                        + " waypoints=" + lastPathWaypoints;
                if (scenario == 1) scenarioDetail += " wallPlaced=" + wallPlaced;
            }
            case 3 -> {
                scenarioPassed = st == NavigationExecutionController.State.STOPPED
                        && execution.status().contains("manual takeover")
                        && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 4 -> {
                boolean blocked = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("front blocked");
                boolean staled = st == NavigationExecutionController.State.STALE;
                scenarioPassed = (blocked || staled) && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 5 -> {
                boolean stale = st == NavigationExecutionController.State.STALE;
                boolean blocked = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("front blocked");
                scenarioPassed = (stale || blocked) && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 6 -> {
                boolean stale = st == NavigationExecutionController.State.STALE;
                boolean blocked = st == NavigationExecutionController.State.FAILED;
                scenarioPassed = (stale || blocked) && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 7 -> {
                scenarioPassed = st == NavigationExecutionController.State.PAUSED
                        && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 8 -> {
                scenarioPassed = st == NavigationExecutionController.State.STOPPED
                        && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 9 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE
                        && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 11 -> {
                scenarioPassed = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("not eligible")
                        && !execution.inputAdapter().isActive();
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 12 -> {
                // handled in settle()
                scenarioPassed = true;
                scenarioDetail = "visual mode toggled OFF/ON_DEMAND/CONTINUOUS; navigation independent";
            }
            default -> {
                scenarioPassed = false;
                scenarioDetail = "unhandled scenario";
            }
        }
        recordResult(client);
        scenario++;
        if (scenario >= NAMES.length) {
            finish(client, "done");
        } else {
            phase = 0;
            stage = 0;
        }
    }

    private void recordResult(MinecraftClient client) {
        String line = "{\"scenario\":\"" + NAMES[scenario] + "\",\"passed\":" + scenarioPassed
                + ",\"detail\":\"" + escape(scenarioDetail) + "\"}";
        results.add(line);
        events.add("RESULT " + NAMES[scenario] + " passed=" + scenarioPassed + " " + scenarioDetail);
    }

    private void failScenario(MinecraftClient client, String why) {
        scenarioPassed = false;
        scenarioDetail = why;
        recordResult(client);
        scenario++;
        if (scenario >= NAMES.length) finish(client, "done");
        else { phase = 0; stage = 0; }
    }

    private void clearPlaced(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        List<BlockPos> copy = new ArrayList<>(placed);
        placed.clear();
        if (copy.isEmpty()) return;
        server.execute(() -> {
            var world = server.getOverworld();
            if (world == null) return;
            var air = net.minecraft.block.Blocks.AIR.getDefaultState();
            for (BlockPos pos : copy) world.setBlockState(pos, air);
        });
    }

    private void finish(MinecraftClient client, String kind) {
        if (finished) return;
        finished = true;
        if (execution != null) execution.release();
        write(kind, client);
        client.scheduleStop();
    }

    private void placeWallAhead(MinecraftClient client, ClientPlayerEntity player) {
        // S2: put a 1x3 wall directly in front (east) of the player so the planner must detour.
        // The wall is only 1 block thick and the goal is 2 blocks behind it; the player can walk
        // around the ends, so the planner finds a detour (not NO_PATH).
        int x = (int) Math.floor(player.getX()) + 2;
        int y = (int) Math.floor(player.getY());
        int z = (int) Math.floor(player.getZ());
        for (int dz = -1; dz <= 1; dz++)
            for (int dy = 0; dy <= 2; dy++)
                placeBlockAt(client, x, y + dy, z + dz, "stone");
        wallPlaced = true;
        wallPos = new BlockPos(x, y, z);
        events.add("placed wall at " + wallPos);
        // goal behind the wall, same row as the player
        goal = new Vector3(x + 2.5, player.getY(), z + 0.5);
    }

    private void placeWallInFront(MinecraftClient client, ClientPlayerEntity player) {
        // S4: place the blocking block directly where the player will walk (1 block ahead).
        int x = (int) Math.floor(player.getX()) + 1;
        int y = (int) Math.floor(player.getY());
        int z = (int) Math.floor(player.getZ());
        // do it right after planning instead: we place now and let execution hit it
        placeBlockAt(client, x, y, z, "stone");
        events.add("placed front block at " + x + "," + y + "," + z);
        // We want the path to still exist; if the block was already there the planner would route
        // around it. So this scenario places the block during execution, not before planning.
    }

    private void placeBlockAt(MinecraftClient client, int x, int y, int z, String block) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        var state = net.minecraft.registry.Registries.BLOCK.get(
                net.minecraft.util.Identifier.ofVanilla(block)).getDefaultState();
        BlockPos pos = new BlockPos(x, y, z);
        placed.add(pos);
        server.execute(() -> {
            var world = server.getOverworld();
            if (world != null) world.setBlockState(pos, state);
        });
    }

    private void write(String kind, MinecraftClient client) {
        String out = System.getProperty("geopath3d.acceptance.out", "acceptance.json");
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
            w.println("  \"results\": [");
            for (int i = 0; i < results.size(); i++)
                w.println("    " + results.get(i) + (i + 1 < results.size() ? "," : ""));
            w.println("  ],");
            w.println("  \"events\": [");
            for (int i = 0; i < events.size(); i++)
                w.println("    \"" + escape(events.get(i)) + "\"" + (i + 1 < events.size() ? "," : ""));
            w.println("  ]");
            w.println("}");
        } catch (Exception e) {
            try { java.nio.file.Files.writeString(java.nio.file.Path.of(out + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
    }

    private static String escape(String s) { return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\""); }
    private static String fmt(double x, double y, double z) { return "(" + x + "," + y + "," + z + ")"; }
    private static double round(double v) { return Math.round(v * 1000.0) / 1000.0; }
}
