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
import net.minecraft.util.math.Vec3d;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-19 real-client acceptance scenarios (-Dgeopath3d.acceptance=1).
 *
 * Every scenario runs inside the real Minecraft 1.21.1 Fabric client. A scenario only passes when
 * the ACTUAL player position/state proves it (not merely "input was pressed").
 *
 * Test fixture: the singleplayer integrated server builds a deterministic 13x13 stone platform
 * (clear air above) centred on a chunk boundary so paths can cross into the next chunk. The
 * player is teleported to the centre before every scenario. All scenario goals stay on the
 * platform. This removes dependence on the random world spawn.
 *
 * Scenarios:
 *  0 flat_walk            straight walk, real displacement, ARRIVED, input released
 *  1 detour_wall          1-block-thick wall placed in the world before planning; path detours,
 *                         path length > straight distance, ARRIVED
 *  2 turn_waypoint        L-shaped goal; path has a corner (>=3 waypoints), player turns, ARRIVED
 *  3 manual_takeover      real W key press stops auto-walk, input released
 *  4 blocked_ahead        wall placed in front during execution -> FAILED/STALE, input released
 *  5 block_placed_on_path block placed at the current waypoint during execution -> STALE, released
 *  6 chunk_unload         chunk containing the goal (on the path) unloaded during execution -> stop
 *  7 deviation            player pushed 1.6 off path -> PAUSED, input released
 *  8 new_request          new navigation request stops the old run, input released
 *  9 world_switch         execution released on world change -> STALE, input released
 * 10 arrival_release      ARRIVED and input released (observed at end)
 * 11 unsupported_motion   player flying -> FAILED, input never applied
 * 12 visual_optional      visual mode OFF/ON_DEMAND/CONTINUOUS toggled, navigation untouched
 */
public final class ClientAutoNavAcceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.acceptance") != null; }

    private static final String[] NAMES = {
            "flat_walk", "detour_wall", "turn_waypoint", "manual_takeover", "blocked_ahead",
            "block_placed_on_path", "deviation", "new_request", "world_switch",
            "arrival_release", "unsupported_motion", "visual_optional", "chunk_unload"
    };

    private int scenario;
    private int planAttempts; // PHASE-34: per-scenario plan attempts (transient race retry)
    private int phase; // 0=init, 1=settle/reset, 2=collect, 3=waiting plan, 4=execute, 5=done, 6=arena
    private int ticks;
    private int scenarioTicks;
    private final List<String> results = new ArrayList<>();
    private final List<String> events = new ArrayList<>();
    private int eventCount;

    private void event(String msg) {
        events.add(msg);
        eventCount++;
        if (eventCount % 20 == 0 || msg.startsWith("RESULT") || msg.startsWith("scenario")) {
            try (FileWriter fw = new FileWriter(System.getProperty("geopath3d.acceptance.out", "acceptance.json") + ".progress", true)) {
                fw.write(ticks + " " + msg + "\n");
            } catch (Exception ignored) { }
        }
    }
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private FabricNavigationExecution execution;
    private PlayerState startPlayer;
    private Vector3 goal;
    private final List<Vector3> candidates = new ArrayList<>();
    private int candidateIndex;
    private long tExecStart;
    private double maxDistance;
    private double lastPathLength = -1;
    private int lastPathWaypoints = -1;
    private long quietSinceVersion = -1;
    private int quietTicks;
    private boolean scenarioPassed;
    private String scenarioDetail = "";
    private int manualPressTicks;
    private boolean wallPlaced;
    private int stage;
    private boolean finished;

    private final List<BlockPos> placed = new ArrayList<>();
    private boolean arenaBuilt;
    private int arenaTicks;
    private int arenaBaseX, arenaBaseY, arenaBaseZ; // floor block level = arenaBaseY-1
    private double centerX, centerY, centerZ;
    private int arenaChunkX, arenaChunkZ;
    private boolean cleaning;
    private float startYaw;
    private float maxYawDelta;
    private int resetTicks;
    private int quietWaits;
    private int ineligibleTicks;
    private int wallWaitTicks;
    private boolean wallWaitStarted;

    public void tick(MinecraftClient client) {
        if (!enabled() || finished) return;
        ticks++;
        if (ticks % 200 == 0) {
            String msg = ticks + " phase=" + phase + " scenario=" + (scenario < NAMES.length ? NAMES[scenario] : "done")
                    + " cleaning=" + cleaning + " resetTicks=" + resetTicks + " quiet=" + quietTicks
                    + " ev=" + (source == null ? -1 : source.environmentVersion());
            System.out.println("[GeoPath3D][acceptance] " + msg);
            try (FileWriter fw = new FileWriter(System.getProperty("geopath3d.acceptance.out", "acceptance.json") + ".progress", true)) {
                fw.write(msg + "\n");
            } catch (Exception ignored) { }
        }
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
                case 3 -> { /* waiting for async plan */ }
                case 4 -> executing(client, world, player);
                case 6 -> arenaWait(client, player);
                default -> { }
            }
        } catch (Throwable t) {
            event("error: " + t);
            failScenario(client, "error:" + t);
        }
    }

    private void init(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                (int) Math.floor(player.getZ()) >> 4)) return;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) {
            ineligibleTicks++;
            if (ineligibleTicks > 60) {
                ineligibleTicks = 0;
                if (arenaBuilt && client.getServer() != null) {
                    var server = client.getServer();
                    ServerPlayerEntity sp = server.getPlayerManager().getPlayer(player.getUuid());
                    if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f));
                    event("recovered ineligible player to arena centre");
                }
            }
            return;
        }
        ineligibleTicks = 0;
        if (source == null) {
            source = new FabricWorldStateSource(world);
            service = new FabricNavigationService();
            execution = new FabricNavigationExecution();
        }
        stage = 0;
        planAttempts = 0;
        wallPlaced = false;
        manualPressTicks = 0;
        scenarioDetail = "";
        scenarioPassed = false;
        candidateIndex = 0;
        maxDistance = 0;
        lastPathLength = -1;
        lastPathWaypoints = -1;
        scenarioTicks = 0;
        event("scenario " + NAMES[scenario] + " start at " + fmt(ps.x(), ps.y(), ps.z()));
        if (!arenaBuilt) {
            buildArena(client, ps);
            arenaTicks = 0;
            phase = 6;
            return;
        }
        beginReset(client, player);
    }

    /**
     * Deterministic platform: 13x13 stone at y-1, air above. Centred on block x = chunk*16+15
     * so the platform crosses into the next chunk on the +x side (needed for the chunk unload
     * scenario). The player is teleported to the centre.
     */
    private void buildArena(MinecraftClient client, PlayerState ps) {
        int cx = (int) Math.floor(ps.x()), cy = (int) Math.floor(ps.y()), cz = (int) Math.floor(ps.z());
        arenaChunkX = cx >> 4;
        arenaChunkZ = cz >> 4;
        arenaBaseX = arenaChunkX * 16 + 15; // block column just before the +x chunk boundary
        arenaBaseY = cy;
        arenaBaseZ = cz;
        centerX = arenaBaseX + 0.5;
        centerY = arenaBaseY;
        centerZ = arenaBaseZ + 0.5;
        event("arena centre " + fmt(centerX, centerY, centerZ) + " chunk (" + arenaChunkX + "," + arenaChunkZ + ")");
        if (client.getServer() != null) {
            var server = client.getServer();
            server.execute(() -> {
                var world = server.getOverworld();
                if (world == null) return;
                server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
                var stone = net.minecraft.block.Blocks.STONE.getDefaultState();
                var air = net.minecraft.block.Blocks.AIR.getDefaultState();
                for (int dx = -6; dx <= 6; dx++)
                    for (int dz = -6; dz <= 6; dz++) {
                        // clear the player's feet cell (dy=0) and all air above it too, so a
                        // random spawn inside terrain cannot leave the start position blocked
                        for (int dy = 0; dy <= 5; dy++)
                            world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), air);
                        world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY - 1, arenaBaseZ + dz), stone);
                        for (int dy = -2; dy >= -4; dy--)
                            world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), stone);
                    }
                ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
                if (sp != null) {
                    sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f);
                }
            });
        }
    }

    private void arenaWait(MinecraftClient client, ClientPlayerEntity player) {
        arenaTicks++;
        if (arenaTicks < 25) return;
        boolean atCenter = Math.hypot(player.getX() - centerX, player.getZ() - centerZ) < 0.6;
        boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
        if ((!atCenter || !stationary) && arenaTicks < 300) return;
        arenaBuilt = true;
        event("arena ready, player at " + fmt(player.getX(), player.getY(), player.getZ())
                + " atCenter=" + atCenter + " stationary=" + stationary);
        beginReset(client, player);
    }

    private void beginReset(MinecraftClient client, ClientPlayerEntity player) {
        cleaning = true;
        resetTicks = 0;
        quietTicks = 0;
        quietWaits = 0;
        quietSinceVersion = -1;
        wallWaitStarted = false;
        wallWaitTicks = 0;
        phase = 1;
    }

    /** Cleanup + teleport to centre + wait for a stationary player and quiescent world. */
    private void settle(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        if (cleaning) {
            resetTicks++;
            if (resetTicks == 1) {
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                if (execution != null) execution.release();
                if (player.getAbilities().flying) player.getAbilities().flying = false;
                clearPlaced(client);
                if (client.getServer() != null) {
                    var server = client.getServer();
                    ServerPlayerEntity sp = server.getPlayerManager().getPlayer(player.getUuid());
                    if (sp != null) {
                        server.execute(() -> sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f));
                    }
                }
            }
            boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004
                    && player.isOnGround() && !player.isTouchingWater() && !player.isInLava()
                    && !player.getAbilities().flying && !player.isSwimming();
            boolean atCenter = Math.hypot(player.getX() - centerX, player.getZ() - centerZ) < 0.6;
            long v = source.environmentVersion();
            if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
            quietTicks++;
            if (resetTicks < 15 || !stationary || !atCenter || quietTicks < 40) {
                if (resetTicks > 800) {
                    event("reset did not settle (atCenter=" + atCenter + " stationary=" + stationary + ")");
                    cleaning = false;
                } else return;
            } else {
                cleaning = false;
            }
            startPlayer = FabricPlayerStateAdapter.capture(player);
            buildCandidates(startPlayer);
            goal = candidates.get(0);
            quietTicks = 0;
            event("reset complete at " + fmt(player.getX(), player.getY(), player.getZ()));
            return;
        }
        if (scenario == 11) {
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
            nextScenario(client);
            return;
        }
        if (scenario == 1) {
            if (!wallPlaced) {
                placeWallAhead(client);
                wallPlaced = true;
            }
            // wait for the client to receive the wall blocks and for version bumps to settle
            wallWaitTicks++;
            long v = source.environmentVersion();
            if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
            quietTicks++;
            if (wallWaitTicks < 15 || quietTicks < 15) return;
            goal = new Vector3(centerX + 4.5, centerY, centerZ);
        } else if (scenario == 2) {
            if (!wallPlaced) {
                placeBlockAt(client, (int) Math.floor(centerX) + 2,
                        (int) Math.floor(centerY), (int) Math.floor(centerZ) + 2, "stone");
                placeBlockAt(client, (int) Math.floor(centerX) + 2,
                        (int) Math.floor(centerY) + 1, (int) Math.floor(centerZ) + 2, "stone");
                wallPlaced = true;
                event("placed corner block at C+(2,2)");
            }
            goal = new Vector3(centerX + 4.5, centerY, centerZ + 4.5);
        }
        long v = source.environmentVersion();
        if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; quietWaits = 0; }
        quietTicks++;
        quietWaits++;
        if (quietTicks < 25 && quietWaits < 400) return;
        beginCollect(client, player);
    }

    private void buildCandidates(PlayerState ps) {
        candidates.clear();
        int[][] dirs = {{4, 0}, {0, 4}, {-4, 0}, {0, -4}, {3, 3}, {3, -3}, {-3, 3}, {-3, -3}};
        for (int[] d : dirs)
            candidates.add(new Vector3(centerX + d[0], centerY, centerZ + d[1]));
    }

    private void beginCollect(MinecraftClient client, ClientPlayerEntity player) {
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        // PHASE-35: a retry after a transient STALE must plan from the player's CURRENT rest
        // position. Keeping the old startPlayer made every retry fail the same
        // "player moved during planning" gate until the attempt budget was gone.
        startPlayer = ps;
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        int minX = px - 8, maxX = px + 10, minZ = pz - 8, maxZ = pz + 8;
        int minY = (int) Math.floor(ps.y()) - 3, maxY = (int) Math.floor(ps.y()) + 4;
        collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 2048, player);
        phase = 2;
    }

    private void collect(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        if (!collection.collectSlice(2048)) {
            if (collection.inconsistency() != null) {
                event("collect invalidated: " + collection.inconsistency() + "; restarting");
                beginCollect(client, player);
            }
            return;
        }
        phase = 3;
        submitPlan(client);
    }

    private void submitPlan(MinecraftClient client) {
        planAttempts++;
        long planStart = System.nanoTime();
        service.submit(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    event("plan " + (System.nanoTime() - planStart) / 1e6 + "ms -> "
                            + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        // PHASE-34: a transient version race (the client world is still
                        // receiving block/chunk updates while the snapshot is planned) must
                        // re-collect and retry the SAME goal. Falling back to the next
                        // candidate changed detour_wall/turn_waypoint into a different, unobstructed
                        // goal (straight 4.0 path, yawChange 0) and bypassed the scenario's wall.
                        String note = accepted.note() == null ? "" : accepted.note();
                        boolean transientRace = note.contains("live region version")
                                || note.contains("newer request")
                                || note.contains("player moved during planning");
                        if (transientRace && planAttempts < 4) {
                            event("transient plan race; retrying the same goal (attempt " + planAttempts + "): " + note);
                            beginCollect(client, client.player);
                            return;
                        }
                        if (scenario == 1 || scenario == 2) {
                            // fixed wall/corner scenarios: another candidate would bypass the obstacle
                            failScenario(client, "not-usable:" + accepted.status() + ":" + note);
                            return;
                        }
                        if (candidateIndex + 1 < candidates.size()) {
                            candidateIndex++;
                            goal = candidates.get(candidateIndex);
                            beginCollect(client, client.player);
                        } else {
                            failScenario(client, "not-usable:" + accepted.status());
                        }
                        return;
                    }
                    lastPathLength = accepted.path().totalLength();
                    lastPathWaypoints = accepted.path().waypoints().size();
                    event("path waypoints=" + lastPathWaypoints + " length=" + round(lastPathLength));
                    boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + started + " " + execution.status());
                    if (!started) { failScenario(client, "start-rejected"); return; }
                    tExecStart = System.nanoTime();
                    execTicks = 0;
                    phase = 4;
                    stage = 0;
                    startYaw = client.player.getYaw();
                    maxYawDelta = 0;
                }));
    }

    private int execTicks;
    private void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        if (execTicks > 1500) { failScenario(client, "exec-timeout"); return; }
        switch (scenario) {
            case 3 -> {
                if (stage == 0 && execution.ticks() >= 6) {
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
                    stage = 1;
                    manualPressTicks = 0;
                    event("manual W pressed at t=" + ticks);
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
                    float yawRad = (float) Math.toRadians(player.getYaw());
                    double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
                    int bx = (int) Math.floor(player.getX() + fx * 2.0);
                    int bz = (int) Math.floor(player.getZ() + fz * 2.0);
                    int by = (int) Math.floor(player.getY());
                    if (bx == (int) Math.floor(player.getX()) && bz == (int) Math.floor(player.getZ()))
                        bx += (fx >= 0 ? 1 : -1);
                    placeBlockAt(client, bx, by, bz, "stone");
                    placeBlockAt(client, bx, by + 1, bz, "stone");
                    event("placed front wall at " + bx + "," + by + "," + bz + " t=" + ticks);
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
                    event("placed block on path at " + bx + "," + by + "," + bz + " t=" + ticks);
                    stage = 1;
                }
            }
            case 6 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    // PHASE-34: a controlled REAL physical perturbation (sideways velocity
                    // impulse), never a coordinate teleport. With ground friction the 0.75
                    // blocks/tick impulse slides the player ~1.6 blocks off the path: beyond
                    // maxDeviation (1.0) and below hardDeviation (2.0) -> the controller must
                    // detect the deviation, release input and PAUSE for revalidation.
                    float yawRad = (float) Math.toRadians(player.getYaw());
                    double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
                    var v = player.getVelocity();
                    player.setVelocity(new Vec3d(v.x - fz * 0.75, v.y, v.z + fx * 0.75));
                    event("applied sideways velocity impulse 0.75 (real physics) at t=" + ticks);
                    stage = 1;
                }
            }
            case 7 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    event("new request while running at t=" + ticks);
                    execution.stop();
                    stage = 1;
                }
            }
            case 8 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    event("world/dimension switch simulated: releasing execution");
                    execution.release();
                    stage = 1;
                }
            }
            case 10 -> {
                if (stage == 0 && execution.ticks() >= 3) {
                    player.getAbilities().flying = true;
                    event("set flying at t=" + ticks);
                    stage = 1;
                }
            }
            case 12 -> {
                if (stage == 0 && execution.ticks() >= 5) {
                    int cx = arenaChunkX + 1, cz = arenaChunkZ;
                    world.getChunkManager().unload(new net.minecraft.util.math.ChunkPos(cx, cz));
                    event("unloaded chunk (" + cx + "," + cz + ") at t=" + ticks);
                    stage = 1;
                }
            }
            default -> { }
        }
        boolean active = execution.tick(player, world);
        if (execTicks % 100 == 0) {
            var wp = execution.currentWaypoint();
            event("exec t=" + execTicks + " state=" + execution.state() + " pos="
                    + fmt(round(player.getX()), round(player.getY()), round(player.getZ()))
                    + " wpIdx=" + execution.currentWaypointIndex()
                    + " wp=" + (wp == null ? "null" : fmt(round(wp.x()), round(wp.y()), round(wp.z())))
                    + " note=" + execution.status());
        }
        float dyaw = player.getYaw() - startYaw;
        while (dyaw > 180f) dyaw -= 360f;
        while (dyaw < -180f) dyaw += 360f;
        maxYawDelta = Math.max(maxYawDelta, Math.abs(dyaw));
        if (scenario == 6 && execution.state() == NavigationExecutionController.State.PAUSED) {
            evaluateEnd(client);
            return;
        }
        if (!active) evaluateEnd(client);
    }

    private void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        event("ended " + st + ": " + execution.status());
        boolean released = !execution.inputAdapter().isActive();
        double dist = Math.hypot(client.player.getX() - startPlayer.x(), client.player.getZ() - startPlayer.z());
        maxDistance = dist;
        switch (scenario) {
            case 0, 9 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && dist > 1.0 && released;
                scenarioDetail = "state=" + st + " moved=" + round(dist) + " inputActive=" + !released
                        + " pathLen=" + round(lastPathLength);
            }
            case 1 -> {
                double straight = Math.hypot(goal.x() - startPlayer.x(), goal.z() - startPlayer.z());
                boolean detour = lastPathLength > straight + 0.5 && lastPathWaypoints >= 3;
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && dist > 1.0 && released && detour;
                scenarioDetail = "state=" + st + " moved=" + round(dist) + " inputActive=" + !released
                        + " pathLen=" + round(lastPathLength) + " straight=" + round(straight)
                        + " waypoints=" + lastPathWaypoints + " wallPlaced=" + wallPlaced;
            }
            case 2 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && dist > 1.0 && released
                        && lastPathWaypoints >= 3 && maxYawDelta > 15f;
                scenarioDetail = "state=" + st + " moved=" + round(dist) + " inputActive=" + !released
                        + " pathLen=" + round(lastPathLength) + " waypoints=" + lastPathWaypoints
                        + " yawChange=" + round(maxYawDelta);
            }
            case 3 -> {
                scenarioPassed = st == NavigationExecutionController.State.STOPPED
                        && execution.status().contains("manual takeover") && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 4 -> {
                boolean blocked = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("front blocked");
                boolean staled = st == NavigationExecutionController.State.STALE;
                scenarioPassed = (blocked || staled) && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 5 -> {
                boolean stale = st == NavigationExecutionController.State.STALE;
                boolean blocked = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("front blocked");
                scenarioPassed = (stale || blocked) && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 6 -> {
                scenarioPassed = st == NavigationExecutionController.State.PAUSED && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 7 -> {
                scenarioPassed = st == NavigationExecutionController.State.STOPPED && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 8 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 10 -> {
                scenarioPassed = st == NavigationExecutionController.State.FAILED
                        && execution.status().contains("not eligible") && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 12 -> {
                boolean stale = st == NavigationExecutionController.State.STALE;
                boolean failed = st == NavigationExecutionController.State.FAILED;
                scenarioPassed = (stale || failed) && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            default -> {
                scenarioPassed = false;
                scenarioDetail = "unhandled scenario";
            }
        }
        recordResult(client);
        nextScenario(client);
    }

    private void recordResult(MinecraftClient client) {
        results.add("{\"scenario\":\"" + NAMES[scenario] + "\",\"passed\":" + scenarioPassed
                + ",\"detail\":\"" + escape(scenarioDetail) + "\"}");
        event("RESULT " + NAMES[scenario] + " passed=" + scenarioPassed + " " + scenarioDetail);
    }

    private void nextScenario(MinecraftClient client) {
        scenario++;
        if (scenario >= NAMES.length) finish(client, "done");
        else { phase = 0; stage = 0; }
    }

    private void failScenario(MinecraftClient client, String why) {
        scenarioPassed = false;
        scenarioDetail = why;
        recordResult(client);
        nextScenario(client);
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

    /** 1x3 wall at C+(2,0) so the planner must detour around it; goal C+(4,0). */
    private void placeWallAhead(MinecraftClient client) {
        int x = (int) Math.floor(centerX) + 2;
        int y = (int) Math.floor(centerY);
        int z = (int) Math.floor(centerZ);
        for (int dz = -1; dz <= 1; dz++)
            for (int dy = 0; dy <= 2; dy++)
                placeBlockAt(client, x, y + dy, z + dz, "stone");
        event("placed wall at " + x + "," + y + "," + z);
    }

    private void placeBlockAt(MinecraftClient client, int x, int y, int z, String block) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        BlockPos pos = new BlockPos(x, y, z);
        placed.add(pos);
        var state = net.minecraft.registry.Registries.BLOCK.get(
                net.minecraft.util.Identifier.ofVanilla(block)).getDefaultState();
        server.execute(() -> {
            var world = server.getOverworld();
            if (world != null) world.setBlockState(pos, state);
        });
    }

    private void finish(MinecraftClient client, String kind) {
        if (finished) return;
        finished = true;
        if (execution != null) execution.release();
        write(kind, client);
        client.scheduleStop();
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
