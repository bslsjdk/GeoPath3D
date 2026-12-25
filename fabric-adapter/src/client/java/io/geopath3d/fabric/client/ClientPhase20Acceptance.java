package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldEventHooks;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.LocalSupportQuery;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import net.minecraft.block.Block;
import net.minecraft.block.Blocks;
import net.minecraft.block.BlockState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.network.packet.s2c.play.ChunkDataS2CPacket;
import net.minecraft.network.packet.s2c.play.UnloadChunkS2CPacket;
import net.minecraft.registry.Registries;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.Identifier;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.world.World;
import net.minecraft.world.chunk.WorldChunk;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-20 real-client acceptance scenarios (-Dgeopath3d.phase20=1).
 *
 * Every scenario runs inside the real Minecraft 1.21.1 Fabric client and only passes when the
 * ACTUAL client world/player proves it. Chunk refreshes are real ChunkDataS2CPackets built from
 * the integrated server's chunk and sent to the client's network handler; unloads are real
 * UnloadChunkS2CPackets. The world switch scenario teleports the real server player to the
 * nether and back.
 *
 * Scenarios:
 *  0 refresh_same_stales      full chunk-data refresh with identical content: chunk stays
 *                             LOADED, execution goes STALE, input released
 *  1 refresh_obstacle_stales  refresh carries a new wall on the path: STALE, released
 *  2 unload_reload_replan     real unload of a path chunk -> STALE; reload -> LOADED
 *  3 refresh_during_collect   refresh while collecting: collector restarts, ends consistent
 *  4 adjacent_fence_change    neighbor-dependent fence shape changed by a block OUTSIDE the
 *                             corridor -> STALE
 *  5 history_truncated        >4096 changes overflow history -> incomplete range -> STALE
 *  6 hooks_incomplete         partial hook capabilities -> unreliable, start refused
 *  7 world_switch_history     real dimension change -> STALE, released
 *  8 continuous_changes       unrelated changes continue, corridor change STALE
 *  9 stairs_gap_support       real stair sub-shapes: support on the top step only
 * 10 slab_fence_support       real slab/fence sub-shapes support only where solid
 * 11 input_release_keyboard   after ARRIVED the real W key moves the player again
 * 12 slowdown_no_exponential  vanilla SlowDown (sneaking) does not decay input each tick
 * 13 yaw_keeps_pitch          steering never resets the player's pitch
 * 14 replan_after_refresh     STALE after refresh, fresh plan is usable and ARRIVES
 */
public class ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase20") != null; }

    /** PHASE-21: lets the real-client acceptance subclass reuse this driver with its own scenarios. */
    protected boolean isEnabled() { return enabled(); }

    /** PHASE-21: output JSON path; the subclass points this at its own property. */
    protected String outPath() {
        return System.getProperty("geopath3d.phase20.out", "phase20.json");
    }

    /** PHASE-21: lets the real-client acceptance subclass reuse this driver with its own scenarios. */
    protected ClientPhase20Acceptance() { }

    protected String[] NAMES = {
            "refresh_same_stales", "refresh_obstacle_stales", "unload_reload_replan",
            "refresh_during_collect", "adjacent_fence_change", "history_truncated",
            "hooks_incomplete", "world_switch_history", "continuous_changes",
            "stairs_gap_support", "slab_fence_support", "input_release_keyboard",
            "slowdown_no_exponential", "yaw_keeps_pitch", "replan_after_refresh"
    };

    protected int scenario, phase, ticks, scenarioTicks, stage, execTicks, setupTicks;
    protected int tickLimit = 30000;
    // PHASE-29 per-scenario phase timing & resource metrics (extra JSON section only; no criteria changes)
    protected long p29CleanTicks, p29SetupTicks, p29CollectTicks, p29PlanWaitTicks, p29ExecTicks, p29ScenarioStartTick, p29HeapPeak;
    private long p29GcStart;
    private int p29LastRecordedScenario = -1;
    protected final io.geopath3d.runtime.ScenarioPerfMetrics p29Metrics = new io.geopath3d.runtime.ScenarioPerfMetrics();
    private final List<String> results = new ArrayList<>();
    protected final List<String> events = new ArrayList<>();
    private int eventCount;
    protected FabricWorldStateSource source;
    protected FabricNavigationService service;
    protected FabricWorldSnapshotService collection;
    protected FabricNavigationExecution execution;
    protected PlayerState startPlayer;
    protected Vector3 goal;
    protected final List<Vector3> candidates = new ArrayList<>();
    protected int candidateIndex;
    protected boolean scenarioPassed;
    protected String scenarioDetail = "";
    protected boolean finished, arenaBuilt;
    protected int arenaTicks, arenaBaseX, arenaBaseY, arenaBaseZ, arenaChunkX, arenaChunkZ;
    protected double centerX, centerY, centerZ;
    protected boolean cleaning;
    private int resetTicks, quietTicks, quietWaits, ineligibleTicks;
    private long quietSinceVersion = -1;
    private float startYaw;
    private double maxYawDelta, lastPathLength = -1;
    protected int lastPathWaypoints = -1;
    private long versionAtFlood;
    private boolean floodSent, refreshSent, unloadSent, teleportedNether;
    private int floodWaitTicks;
    private int collectSlices;
    private long refreshVersion = -1;
    private long reloadBaseVersion = -1;
    private io.geopath3d.runtime.RegionVersion floodHandleVersion;
    private io.geopath3d.path.Path floodPath;
    private io.geopath3d.runtime.ChunkCoverage floodCoverage;
    private int floodTicks;
    private boolean floodDone;
    private double slowWindow1 = -1, slowWindow2 = -1, lastSlowX, lastSlowZ;
    private int slowTicks;
    private float pitchMin = Float.MAX_VALUE, pitchMax = -Float.MAX_VALUE;
    private boolean sawCollectRestart;
    private long lastScanned;
    private boolean unloadChecked, reloadSent;
    private double moveAfterRelease;
    private boolean pressedW;
    private int keyTicks;
    private boolean refreshedOnce;
    private long baseVersion;
    private boolean started;

    protected void event(String msg) {
        events.add(msg);
        eventCount++;
        if (eventCount % 10 == 0 || msg.startsWith("RESULT") || msg.startsWith("scenario")) {
            try (FileWriter fw = new FileWriter(outPath() + ".progress", true)) {
                fw.write(ticks + " " + msg + "\n");
            } catch (Exception ignored) { }
        }
    }

    public void tick(MinecraftClient client) {
        if (!isEnabled() || finished) return;
        ticks++;
        if (ticks % 200 == 0) {
            System.out.println("[GeoPath3D][phase20] " + ticks + " phase=" + phase + " scenario="
                    + (scenario < NAMES.length ? NAMES[scenario] : "done")
                    + " cleaning=" + cleaning + " resetTicks=" + resetTicks);
        }
        if (ticks > tickLimit) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) {
            if (ticks > 900 && phase == 1 && scenario == 7) return;
            if (ticks > 900) finish(client, "no-world");
            return;
        }
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        try {
            int p29PhaseBefore = phase;
            switch (phase) {
                case 0 -> init(client, world, player);
                case 1 -> settle(client, world, player);
                case 2 -> setup(client, world, player);
                case 3 -> collect(client, player);
                case 4 -> { }
                case 5 -> executing(client, world, player);
                case 6 -> extra(client, world, player);
                default -> { }
            }
            p29AccumulatePhase(p29PhaseBefore);
        } catch (Throwable t) {
            event("error: " + t);
            failScenario(client, "error:" + t);
        }
    }

    protected void init(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (world.getRegistryKey() != World.OVERWORLD) {
            // returning from the nether: wait for the server to bring the player back
            teleportBack(client, player);
            return;
        }
        if (!world.isChunkLoaded((int) Math.floor(player.getX()) >> 4,
                (int) Math.floor(player.getZ()) >> 4)) return;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) {
            ineligibleTicks++;
            if (ineligibleTicks > 60) {
                ineligibleTicks = 0;
                if (arenaBuilt) teleportCenter(client, player);
            }
            return;
        }
        ineligibleTicks = 0;
        if (source == null || source.world() != world) {
            source = new FabricWorldStateSource(world);
            service = new FabricNavigationService();
            execution = new FabricNavigationExecution();
        }
        stage = 0; execTicks = 0; setupTicks = 0; scenarioTicks = 0;
        scenarioPassed = false; scenarioDetail = "";
        candidateIndex = 0; maxYawDelta = 0; lastPathLength = -1; lastPathWaypoints = -1;
        floodSent = false; refreshSent = false; unloadSent = false; teleportedNether = false;
        sawCollectRestart = false; unloadChecked = false; reloadSent = false;
        refreshedOnce = false; started = false; pressedW = false; keyTicks = 0;
        slowWindow1 = -1; slowWindow2 = -1; slowTicks = 0; moveAfterRelease = 0;
        collectSlices = 0; floodTicks = 0; floodDone = false;
        pitchMin = Float.MAX_VALUE; pitchMax = -Float.MAX_VALUE;
        p29CleanTicks = p29SetupTicks = p29CollectTicks = p29PlanWaitTicks = p29ExecTicks = 0;
        p29ScenarioStartTick = ticks;
        p29HeapPeak = Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory();
        p29GcStart = io.geopath3d.runtime.ScenarioPerfMetrics.currentGcTimeMs();
        event("scenario " + NAMES[scenario] + " start at " + fmt(ps.x(), ps.y(), ps.z()));
        if (!arenaBuilt) {
            buildArena(client, ps);
            arenaTicks = 0;
            phase = 6;
            return;
        }
        beginReset(client, player);
    }

    private void teleportCenter(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        var sp = server.getPlayerManager().getPlayer(player.getUuid());
        if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f));
    }

    private void teleportBack(MinecraftClient client, ClientPlayerEntity player) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        var sp = server.getPlayerManager().getPlayer(player.getUuid());
        if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f));
    }

    protected void buildArena(MinecraftClient client, PlayerState ps) {
        int cx = (int) Math.floor(ps.x()), cy = (int) Math.floor(ps.y()), cz = (int) Math.floor(ps.z());
        arenaChunkX = cx >> 4; arenaChunkZ = cz >> 4;
        arenaBaseX = arenaChunkX * 16 + 15;
        arenaBaseY = cy;
        arenaBaseZ = cz;
        centerX = arenaBaseX + 0.5; centerY = arenaBaseY; centerZ = arenaBaseZ + 0.5;
        event("arena centre " + fmt(centerX, centerY, centerZ));
        if (client.getServer() != null) {
            var server = client.getServer();
            server.execute(() -> {
                var world = server.getOverworld();
                if (world == null) return;
                server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
                var stone = Blocks.STONE.getDefaultState();
                var air = Blocks.AIR.getDefaultState();
                for (int dx = -6; dx <= 6; dx++)
                    for (int dz = -6; dz <= 6; dz++) {
                        for (int dy = 0; dy <= 5; dy++)
                            world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), air);
                        world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY - 1, arenaBaseZ + dz), stone);
                        for (int dy = -2; dy >= -4; dy--)
                            world.setBlockState(new BlockPos(arenaBaseX + dx, arenaBaseY + dy, arenaBaseZ + dz), stone);
                    }
                var sp = server.getPlayerManager().getPlayer(client.player.getUuid());
                if (sp != null) sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f);
            });
        }
    }

    protected void arenaWait(MinecraftClient client, ClientPlayerEntity player) {
        arenaTicks++;
        if (arenaTicks < 25) return;
        boolean atCenter = Math.hypot(player.getX() - centerX, player.getZ() - centerZ) < 0.6;
        boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
        if ((!atCenter || !stationary) && arenaTicks < 300) return;
        arenaBuilt = true;
        event("arena ready at " + fmt(player.getX(), player.getY(), player.getZ()));
        beginReset(client, player);
    }

    protected void beginReset(MinecraftClient client, ClientPlayerEntity player) {
        cleaning = true; resetTicks = 0; quietTicks = 0; quietWaits = 0; quietSinceVersion = -1;
        phase = 1;
    }

    protected void settle(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        scenarioTicks++;
        if (cleaning) {
            resetTicks++;
            if (resetTicks == 1) {
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                if (execution != null) execution.release();
                if (player.getAbilities().flying) player.getAbilities().flying = false;
                player.setSneaking(false);
                clearPlaced(client);
                teleportCenter(client, player);
            }
            // PHASE-29: previously only tick 1 teleported the player back; if the player still had
            // residual motion or an earlier queued action nudged them off-center, settle() spun
            // until the 800-tick timeout (40 s per scenario). Re-anchor position every 20 ticks
            // while far from centre; quietTicks >= 30 (1.5s world silence) is STILL required.
            if (resetTicks % 20 == 0 && Math.hypot(player.getX() - centerX, player.getZ() - centerZ) >= 0.6) {
                teleportCenter(client, player);
            }
            boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004
                    && player.isOnGround() && !player.isTouchingWater() && !player.isInLava()
                    && !player.getAbilities().flying && !player.isSwimming();
            boolean atCenter = Math.hypot(player.getX() - centerX, player.getZ() - centerZ) < 0.6;
            // PHASE-29: global environmentVersion() increments on unrelated chunk updates/mob
            // traffic across the whole loaded area, so quietTicks almost never reached 30 and
            // settle() timed out at 800 ticks (40s x 15 scenarios). Scope silence to the arena
            // chunk (the region scenarios actually edit) when chunk versions are reliable.
            long v = source.reliableChunkVersions()
                    ? source.chunkVersion(arenaChunkX * 16, arenaChunkZ * 16)
                    : source.environmentVersion();
            if (v != quietSinceVersion) { quietSinceVersion = v; quietTicks = 0; return; }
            quietTicks++;
            if (resetTicks < 15 || !stationary || !atCenter || quietTicks < 30) {
                if (resetTicks > 800) { event("reset did not settle"); cleaning = false; }
                else return;
            } else cleaning = false;
            startPlayer = FabricPlayerStateAdapter.capture(player);
            buildCandidates();
            goal = candidates.get(0);
            quietTicks = 0;
            event("reset complete at " + fmt(player.getX(), player.getY(), player.getZ()));
            phase = 2; setupTicks = 0;
            return;
        }
    }

    private void buildCandidates() {
        candidates.clear();
        int[][] dirs = {{4, 0}, {0, 4}, {-4, 0}, {0, -4}, {3, 3}, {3, -3}, {-3, 3}, {-3, -3}};
        for (int[] d : dirs) candidates.add(new Vector3(centerX + d[0], centerY, centerZ + d[1]));
    }

    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        switch (scenario) {
            case 6 -> { doHooksIncomplete(client, world); return; }
            case 9 -> { doStairsSupport(client, world, player); return; }
            case 10 -> { doSlabFenceSupport(client, world, player); return; }
            case 4 -> {
                if (setupTicks == 1) {
                    placeBlock(client, arenaX(2), arenaY(), arenaZ(-1), "oak_fence");
                    event("placed fence at corridor-side block z-1");
                }
                if (setupTicks < 25) return;
            }
            case 5 -> {
                if (setupTicks == 1) {
                    prepareFloodScenario(client, player);
                }
                if (setupTicks < 3) return;
                phase = 6;
                return;
            }
            case 13 -> {
                if (setupTicks == 1) {
                    client.player.setPitch(25f);
                    client.player.setYaw(0f);
                    event("pitch set to 25");
                }
                if (setupTicks < 5) return;
            }
            default -> { if (setupTicks < 3) return; }
        }
        beginPlan(client, player);
    }

    protected int arenaX(int d) { return arenaBaseX + d; }
    protected int arenaY() { return arenaBaseY; }
    protected int arenaZ(int d) { return arenaBaseZ + d; }

    protected void beginPlan(MinecraftClient client, ClientPlayerEntity player) {
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        startPlayer = ps;
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        collection = service.startCollection(source, px - 8, (int) Math.floor(ps.y()) - 3, pz - 8,
                px + 10, (int) Math.floor(ps.y()) + 4, pz + 8, 0.5, 512, player);
        lastScanned = 0;
        collectSlices = 0;
        refreshVersion = -1;
        phase = 3;
    }

    protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        if (scenario == 3 && refreshSent && refreshVersion >= 0
                && source.environmentVersion() == refreshVersion) {
            return; // wait for the real refresh packet to be applied by the client
        }
        long before = collection.scannedBlocks();
        boolean done = collection.collectSlice(512);
        long after = collection.scannedBlocks();
        if (scenario == 3 && !refreshSent && after > 0) {
            refreshVersion = source.environmentVersion();
            refreshChunk(client, arenaChunkX, arenaChunkZ);
            refreshSent = true;
            event("sent chunk refresh during collection at scanned=" + after);
            return;
        }
        if (scenario == 3 && collection.restartCount() > 0) sawCollectRestart = true;
        if (!done) {
            if (collection.inconsistency() != null) {
                event("collect invalidated: " + collection.inconsistency() + "; restarting");
                beginPlan(client, player);
            }
            return;
        }
        if (scenario == 3) {
            boolean ok = sawCollectRestart && collection.isConsistent()
                    && collection.completedVersion() != null
                    && collection.completedVersion().matches(collection.baselineVersion())
                    && collection.restartCount() > 0;
            scenarioPassed = ok;
            scenarioDetail = "restarts=" + collection.restartCount() + " consistent=" + collection.isConsistent()
                    + " scanned=" + collection.scannedBlocks() + " completed=" + (collection.completedVersion() != null);
            recordResult(client);
            nextScenario(client);
            return;
        }
        phase = 4;
        submitPlan(client);
    }

    protected void submitPlan(MinecraftClient client) {
        service.submit(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        if (candidateIndex + 1 < candidates.size()) {
                            candidateIndex++;
                            goal = candidates.get(candidateIndex);
                            beginPlan(client, client.player);
                        } else failScenario(client, "not-usable:" + accepted.status());
                        return;
                    }
                    lastPathLength = accepted.path().totalLength();
                    lastPathWaypoints = accepted.path().waypoints().size();
                    baseVersion = source.environmentVersion();
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + ok + " " + execution.status());
                    if (!ok) { failScenario(client, "start-rejected"); return; }
                    started = true;
                    execTicks = 0; stage = 0;
                    startYaw = client.player.getYaw();
                    lastSlowX = client.player.getX(); lastSlowZ = client.player.getZ();
                    phase = 5;
                }));
    }

    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        if (execTicks > 1800) { failScenario(client, "exec-timeout"); return; }
        switch (scenario) {
            case 0 -> { // refresh with identical content
                if (stage == 0 && execution.ticks() >= 5) {
                    refreshChunk(client, arenaChunkX, arenaChunkZ);
                    event("sent identical chunk refresh at t=" + ticks);
                    stage = 1;
                }
            }
            case 1 -> { // refresh carrying a new wall on the path
                if (stage == 0 && execution.ticks() >= 5) {
                    refreshWithWall(client);
                    event("sent chunk refresh with wall on path at t=" + ticks);
                    stage = 1;
                }
            }
            case 2 -> { // real unload of the path chunk crossing the boundary
                if (stage == 0 && execution.ticks() >= 5) {
                    unloadChunk(client, arenaChunkX + 1, arenaChunkZ);
                    event("sent unload for chunk (" + (arenaChunkX + 1) + "," + arenaChunkZ + ")");
                    stage = 1;
                }
            }
            case 4 -> { // neighbor-dependent fence change triggered from outside the corridor
                if (stage == 0 && execution.ticks() >= 5) {
                    placeBlock(client, arenaX(2), arenaY(), arenaZ(-2), "stone");
                    event("placed stone at z-2 next to fence");
                    stage = 1;
                }
            }
            case 7 -> { // world switch (dimension change)
                if (stage == 0 && execution.ticks() >= 5) {
                    teleportNether(client);
                    event("teleporting player to the nether");
                    stage = 1;
                }
            }
            case 8 -> { // unrelated changes continue, corridor change stales
                if (stage == 0 && execution.ticks() >= 5) {
                    placeBlock(client, arenaX(0), arenaY(), arenaZ(-4), "stone");
                    placeBlock(client, arenaX(0), arenaY(), arenaZ(-4) + 1, "stone");
                    event("placed unrelated blocks far from corridor");
                    stage = 1;
                } else if (stage == 1 && execution.ticks() >= 12 && execution.state()
                        == NavigationExecutionController.State.RUNNING) {
                    placeBlock(client, arenaX(2), arenaY(), arenaZ(0), "stone");
                    event("placed corridor block");
                    stage = 2;
                }
            }
            case 12 -> { // SlowDown does not compound (vanilla Input.tick on the injected input)
                if (stage == 0 && execution.ticks() >= 2) {
                    var in = player.input;
                    float base = in.movementForward;
                    float first = 0f, last = 0f;
                    in.tick(true, 0.3f);
                    first = in.movementForward;
                    for (int i = 0; i < 8; i++) in.tick(true, 0.3f);
                    last = in.movementForward;
                    // release: the vanilla keyboard tick without SlowDown restores the base
                    in.tick(false, 0.3f);
                    float restored = in.movementForward;
                    scenarioPassed = base > 0.1f && Math.abs(first - base * 0.3f) < 1e-4
                            && Math.abs(last - first) < 1e-4
                            && Math.abs(restored - base) < 1e-4;
                    scenarioDetail = "base=" + base + " first=" + first + " last=" + last
                            + " restored=" + restored;
                    stage = 1;
                    recordResult(client);
                    nextScenario(client);
                    return;
                }
            }
            case 13 -> { // pitch preserved while steering
                pitchMin = Math.min(pitchMin, player.getPitch());
                pitchMax = Math.max(pitchMax, player.getPitch());
            }
            case 14 -> { // refresh -> STALE -> fresh plan -> ARRIVE
                if (stage == 0 && execution.ticks() >= 5) {
                    refreshChunk(client, arenaChunkX, arenaChunkZ);
                    event("refresh sent for replan scenario");
                    stage = 1;
                }
            }
            default -> { }
        }
        boolean active = execution.tick(player, world);
        float dyaw = player.getYaw() - startYaw;
        while (dyaw > 180f) dyaw -= 360f;
        while (dyaw < -180f) dyaw += 360f;
        maxYawDelta = Math.max(maxYawDelta, Math.abs(dyaw));
        if (scenario == 11) {
            if (stage == 1) {
                keyTicks++;
                if (keyTicks <= 8) moveAfterRelease = Math.max(moveAfterRelease,
                        Math.hypot(player.getX() - startPlayer.x(), player.getZ() - startPlayer.z()));
                if (keyTicks == 8) {
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                    stage = 2;
                    event("released W, moved=" + round(moveAfterRelease));
                }
                if (stage == 2) evaluateEnd(client);
                return;
            }
        }
        if (scenario == 12 && stage == 1) {
            if (slowTicks >= 16 || !active) {
                player.setSneaking(false);
                // window2/window1 near 1 means no exponential decay
                double ratio = slowWindow1 > 0 ? slowWindow2 / slowWindow1 : 0;
                scenarioPassed = slowWindow1 > 0.02 && slowWindow2 > 0.02 && ratio > 0.7;
                scenarioDetail = "window1=" + round(slowWindow1) + " window2=" + round(slowWindow2)
                        + " ratio=" + round(ratio) + " state=" + execution.state();
                recordResult(client);
                nextScenario(client);
                return;
            }
        }
        if (scenario == 7 && stage == 1) {
            if (!active || world.getRegistryKey() != World.OVERWORLD) {
                NavigationExecutionController.State st = execution.state();
                boolean released = !execution.inputAdapter().isActive();
                scenarioPassed = st == NavigationExecutionController.State.STALE && released;
                scenarioDetail = "state=" + st + " note=" + execution.status() + " world=" + world.getRegistryKey();
                event("world switch result: " + scenarioDetail);
                recordResult(client);
                teleportBack(client, player);
                nextScenario(client);
                return;
            }
            return;
        }
        if (!active) evaluateEnd(client);
    }

    protected void extra(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        // used for arena wait and for the unload/reload check after STALE
        if (!arenaBuilt) { arenaWait(client, player); return; }
        if (scenario == 2 && stage == 1 && !reloadSent) {
            reloadSent = true;
            refreshChunk(client, arenaChunkX + 1, arenaChunkZ);
            event("sent reload chunk data for (" + (arenaChunkX + 1) + "," + arenaChunkZ + ")");
            return;
        }
        if (scenario == 2 && stage == 1 && reloadSent) {
            setupTicks++;
            if (setupTicks < 5) return;
            var st = source.chunkState((arenaChunkX + 1) * 16, arenaChunkZ * 16);
            boolean loaded = world.isChunkLoaded(arenaChunkX + 1, arenaChunkZ) && st == io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED;
            String kinds = kindsSince(reloadBaseVersion);
            boolean reloadRecorded = kinds.contains("chunk-load") || kinds.contains("chunk-refresh");
            scenarioPassed = scenarioPassed && loaded && reloadRecorded;
            scenarioDetail = scenarioDetail + " reloaded=" + loaded + " state=" + st + " reloadKinds=" + kinds;
            recordResult(client);
            nextScenario(client);
            return;
        }
        if (scenario == 5) {
            floodTicks++;
            if (floodTicks > 900) { failScenario(client, "flood-timeout"); return; }
            var range = source.changesBetween(versionAtFlood);
            if (range.complete()) return;
            if (!floodDone) {
                floodDone = true;
                event("history truncated: " + range.note());
                // real source + real live version, handle captured before the flood
                var c = new NavigationExecutionController();
                try {
                    c.start(new NavigationExecutionController.ExecutionHandle(1, floodPath,
                            world, String.valueOf(world.getRegistryKey()), floodHandleVersion, floodCoverage));
                } catch (RuntimeException e) {
                    failScenario(client, "flood-handle-rejected:" + e.getMessage());
                    return;
                }
                var ps = FabricPlayerStateAdapter.capture(player);
                var live = RegionVersion.capture(source, world,
                        String.valueOf(world.getRegistryKey()), arenaBaseX - 4, arenaBaseZ - 4,
                        arenaBaseX + 4, arenaBaseZ + 4);
                var out = c.tick(new NavigationExecutionController.Input(ps, world,
                        String.valueOf(world.getRegistryKey()), live, false, true, true, false,
                        System.nanoTime(), range.changes(), range.complete(), range));
                boolean stale = c.state() == NavigationExecutionController.State.STALE && out.releaseInput();
                boolean noteOk = c.note().contains("truncated") || c.note().contains("gap")
                        || c.note().contains("does not cover");
                scenarioPassed = stale && noteOk;
                scenarioDetail = "state=" + c.state() + " note=" + c.note();
                recordResult(client);
                nextScenario(client);
            }
            return;
        }
        if (scenario == 14 && stage == 1 && !refreshedOnce) {
            boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004
                    && player.isOnGround();
            setupTicks++;
            if (!stationary && setupTicks < 100) return;
            refreshedOnce = true;
            beginPlan(client, player);
            stage = 2;
        }
    }

    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        event("ended " + st + ": " + execution.status());
        boolean released = !execution.inputAdapter().isActive();
        double dist = Math.hypot(client.player.getX() - startPlayer.x(), client.player.getZ() - startPlayer.z());
        switch (scenario) {
            case 0 -> {
                boolean loaded = client.world.isChunkLoaded(arenaChunkX, arenaChunkZ)
                        && source.chunkState(arenaChunkX * 16, arenaChunkZ * 16)
                        == io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED;
                scenarioPassed = st == NavigationExecutionController.State.STALE && released && loaded
                        && kindsSince(baseVersion).contains("chunk-refresh");
                scenarioDetail = "state=" + st + " chunkStillLoaded=" + loaded + " kinds=" + kindsSince(baseVersion)
                        + " note=" + execution.status();
            }
            case 1 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE && released
                        && kindsSince(baseVersion).contains("chunk-refresh");
                scenarioDetail = "state=" + st + " kinds=" + kindsSince(baseVersion)
                        + " note=" + execution.status();
            }
            case 2 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE && released
                        && kindsSince(baseVersion).contains("chunk-unload");
                scenarioDetail = "state=" + st + " kinds=" + kindsSince(baseVersion)
                        + " note=" + execution.status();
                if (scenarioPassed) {
                    reloadBaseVersion = source.environmentVersion();
                    phase = 6; setupTicks = 0; reloadSent = false; stage = 1;
                    return;
                }
            }
            case 4 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 5 -> {
                boolean incomplete = execution.status().contains("truncated")
                        || execution.status().contains("gap")
                        || execution.status().contains("does not cover");
                scenarioPassed = st == NavigationExecutionController.State.STALE && released && incomplete;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 7 -> {
                scenarioPassed = st == NavigationExecutionController.State.STALE && released;
                scenarioDetail = "state=" + st + " note=" + execution.status();
            }
            case 8 -> {
                boolean ranThrough = stage == 2;
                scenarioPassed = st == NavigationExecutionController.State.STALE && released && ranThrough;
                scenarioDetail = "state=" + st + " note=" + execution.status() + " unrelatedSurvived=" + ranThrough;
            }
            case 11 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED;
                if (arrived && released && stage == 0) {
                    stage = 1; keyTicks = 0;
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
                    event("pressed W after arrival");
                    return;
                }
                scenarioPassed = arrived && released && moveAfterRelease > 0.15;
                scenarioDetail = "state=" + st + " movedAfterRelease=" + round(moveAfterRelease);
            }
            case 13 -> {
                boolean pitchOk = pitchMin >= 24f && pitchMax <= 26f;
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released && pitchOk;
                scenarioDetail = "state=" + st + " pitchMin=" + pitchMin + " pitchMax=" + pitchMax;
            }
            case 14 -> {
                if (stage == 1) {
                    boolean stale = st == NavigationExecutionController.State.STALE && released;
                    scenarioPassed = stale;
                    scenarioDetail = "staleAfterRefresh=" + stale + " kinds=" + kindsSince(baseVersion)
                            + " note=" + execution.status();
                    event("refresh staled=" + stale + "; replanning");
                    phase = 6; stage = 1; refreshedOnce = false; setupTicks = 0;
                    return;
                }
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released;
                scenarioDetail = "state=" + st + " moved=" + round(dist) + " note=" + execution.status();
            }
            default -> {
                scenarioPassed = false;
                scenarioDetail = "unhandled scenario";
            }
        }
        recordResult(client);
        nextScenario(client);
    }

    private void doHooksIncomplete(MinecraftClient client, ClientWorld world) {
        FabricWorldEventHooks.HookCapabilities partial =
                new FabricWorldEventHooks.HookCapabilities(false, true, true);
        FabricWorldStateSource partialSource = new FabricWorldStateSource(world, partial);
        boolean reliable = partialSource.reliableChunkVersions();
        boolean tracking = partialSource.supportsChangeTracking();
        var range = partialSource.changesBetween(1);
        var token = RegionVersion.capture(partialSource, world, String.valueOf(world.getRegistryKey()),
                arenaBaseX - 4, arenaBaseZ - 4, arenaBaseX + 4, arenaBaseZ + 4);
        boolean startRejected = false;
        try {
            var c = new NavigationExecutionController();
            var p = io.geopath3d.path.Path.of(List.of(new Vector3(centerX, centerY, centerZ),
                            new Vector3(centerX + 3, centerY, centerZ)),
                    io.geopath3d.runtime.MinecraftPlayerProfiles.fromState(FabricPlayerStateAdapter.capture(client.player)), 1);
            c.start(new NavigationExecutionController.ExecutionHandle(1, p.withValidation(
                            io.geopath3d.validation.ValidationResult.ok(1)), world, "overworld", token,
                    new io.geopath3d.runtime.ChunkCoverage(arenaBaseX - 4, arenaBaseX + 4, arenaBaseZ - 4,
                            arenaBaseZ + 4, arenaBaseY - 3, arenaBaseY + 3,
                            java.util.Map.of(new io.geopath3d.runtime.ChunkKey(arenaChunkX, arenaChunkZ),
                                    io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED))));
        } catch (RuntimeException e) {
            startRejected = true;
        }
        // restore the complete source for the rest of the run
        source = new FabricWorldStateSource(world);
        scenarioPassed = !reliable && !tracking && !range.complete() && !token.reliable() && startRejected;
        scenarioDetail = "reliable=" + reliable + " tracking=" + tracking + " rangeComplete=" + range.complete()
                + " tokenReliable=" + token.reliable() + " startRejected=" + startRejected;
        recordResult(client);
        nextScenario(client);
    }

    private void doStairsSupport(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (setupTicks == 1) {
            // place the stair ON the floor (block y = arenaY) so its top face is at arenaY+1
            placeBlock(client, arenaX(3), arenaY(), arenaZ(3), "stone_stairs");
            setupTicks = 2;
            return;
        }
        if (setupTicks < 20) { setupTicks++; return; }
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        Shape3D shape = source.collisionShapeAt(arenaX(3), arenaY(), arenaZ(3));
        boolean compound = shape instanceof io.geopath3d.geometry.CompoundShape;
        // the source returns world-space boxes; convert the real sub-shapes back to block space
        double bx = arenaX(3), by = arenaY(), bz = arenaZ(3);
        double ux = 0.5, uz = 0.5;
        double gx = 0.5, gz = 0.5;
        boolean found = false;
        if (shape instanceof io.geopath3d.geometry.CompoundShape c) {
            for (Shape3D child : c.children()) {
                var b = child.localBounds();
                if (b.maxY() - by > 0.75) {
                    double lx0 = b.minX() - bx, lx1 = b.maxX() - bx;
                    double lz0 = b.minZ() - bz, lz1 = b.maxZ() - bz;
                    ux = (lx0 + lx1) / 2.0;
                    uz = (lz0 + lz1) / 2.0;
                    // gap probe: over the lower half, footprint (0.6 wide) must NOT overlap the upper step
                    if (lx1 <= 0.5 + 1e-6) gx = 0.85; else if (lx0 >= 0.5 - 1e-6) gx = 0.15;
                    if (lz1 <= 0.5 + 1e-6) gz = 0.85; else if (lz0 >= 0.5 - 1e-6) gz = 0.15;
                    found = true;
                }
            }
        }
        // feet at the stair top face (arenaY + 1)
        PlayerState onStep = PlayerState.ofMinecraftFeet(arenaX(3) + ux, arenaY() + 1, arenaZ(3) + uz,
                0.6, 1.8, true, false, false, false, false, false);
        PlayerState overGap = PlayerState.ofMinecraftFeet(arenaX(3) + gx, arenaY() + 1, arenaZ(3) + gz,
                0.6, 1.8, true, false, false, false, false, false);
        boolean sa = LocalSupportQuery.isSupported(source, onStep);
        boolean sb = LocalSupportQuery.isSupported(source, overGap);
        scenarioPassed = compound && found && sa && !sb;
        scenarioDetail = "compound=" + compound + " upperStep=(" + round(ux) + "," + round(uz)
                + ") gapProbe=(" + round(gx) + "," + round(gz) + ")"
                + " supportOnStep=" + sa + " supportOverLowerHalf=" + sb
                + " (enclosing box would cover both)";
        recordResult(client);
        nextScenario(client);
    }

    private void doSlabFenceSupport(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (setupTicks == 1) {
            placeBlock(client, arenaX(3), arenaY() - 1, arenaZ(-4), "stone_slab");
            placeBlock(client, arenaX(-4), arenaY() - 1, arenaZ(3), "oak_fence");
            setupTicks = 2;
            return;
        }
        if (setupTicks < 20) { setupTicks++; return; }
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        // slab top is at arenaY-0.5
        PlayerState slabTop = PlayerState.ofMinecraftFeet(arenaX(3) + 0.5, arenaY() - 0.5, arenaZ(-4) + 0.5,
                0.6, 1.8, true, false, false, false, false, false);
        PlayerState slabAir = PlayerState.ofMinecraftFeet(arenaX(3) + 0.5, arenaY(), arenaZ(-4) + 0.5,
                0.6, 1.8, true, false, false, false, false, false);
        // fence post top is at arenaY+0.5
        PlayerState fenceTop = PlayerState.ofMinecraftFeet(arenaX(-4) + 0.5, arenaY() + 0.5, arenaZ(3) + 0.5,
                0.6, 1.8, true, false, false, false, false, false);
        PlayerState fenceGap = PlayerState.ofMinecraftFeet(arenaX(-4) + 0.5, arenaY() + 0.5, arenaZ(3) + 1.6,
                0.6, 1.8, true, false, false, false, false, false);
        boolean s1 = LocalSupportQuery.isSupported(source, slabTop);
        boolean s2 = LocalSupportQuery.isSupported(source, slabAir);
        boolean s3 = LocalSupportQuery.isSupported(source, fenceTop);
        boolean s4 = LocalSupportQuery.isSupported(source, fenceGap);
        scenarioPassed = s1 && !s2 && s3 && !s4;
        scenarioDetail = "slabTop=" + s1 + " slabAir=" + s2 + " fencePostTop=" + s3 + " fenceGap=" + s4;
        recordResult(client);
        nextScenario(client);
    }

    // ---- real server-side world helpers ----
    protected void placeBlock(MinecraftClient client, int x, int y, int z, String blockId) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        Block block = Registries.BLOCK.get(Identifier.ofVanilla(blockId));
        BlockState state = block.getDefaultState();
        BlockPos pos = new BlockPos(x, y, z);
        placed.add(pos);
        server.execute(() -> {
            var w = server.getOverworld();
            if (w != null) w.setBlockState(pos, state);
        });
    }

    protected final List<BlockPos> placed = new ArrayList<>();

    protected void clearPlaced(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        List<BlockPos> copy = new ArrayList<>(new java.util.LinkedHashSet<>(placed));
        placed.clear();
        if (copy.isEmpty()) return;
        server.execute(() -> {
            var w = server.getOverworld();
            if (w == null) return;
            var air = Blocks.AIR.getDefaultState();
            for (BlockPos pos : copy) w.setBlockState(pos, air);
        });
    }

    /** Real ChunkDataS2CPacket from the integrated server's chunk (same content). */
    protected void refreshChunk(MinecraftClient client, int cx, int cz) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            WorldChunk chunk = sw.getChunkManager().getWorldChunk(cx, cz);
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (chunk == null || sp == null) return;
            sp.networkHandler.sendPacket(new ChunkDataS2CPacket(chunk, sw.getLightingProvider(), null, null));
        });
    }

    /** Refresh packet whose chunk content already carries a wall on the path. */
    private void refreshWithWall(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        int cx = arenaChunkX, cz = arenaChunkZ;
        int wx = arenaX(2), wy = arenaY(), wz = arenaZ(0);
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            WorldChunk chunk = sw.getChunkManager().getWorldChunk(cx, cz);
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (chunk == null || sp == null) return;
            BlockState stone = Blocks.STONE.getDefaultState();
            chunk.setBlockState(new BlockPos(wx, wy, wz), stone, false);
            chunk.setBlockState(new BlockPos(wx, wy + 1, wz), stone, false);
            sp.networkHandler.sendPacket(new ChunkDataS2CPacket(chunk, sw.getLightingProvider(), null, null));
        });
    }

    /** Real UnloadChunkS2CPacket for the given chunk. */
    private void unloadChunk(MinecraftClient client, int cx, int cz) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (sp != null) sp.networkHandler.sendPacket(new UnloadChunkS2CPacket(new ChunkPos(cx, cz)));
        });
    }

    /** Floods 4200 real block updates inside the loaded chunk to overflow the 4096-entry history. */
    private void floodChanges(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            ServerWorld sw = server.getOverworld();
            if (sw == null) return;
            BlockState stone = Blocks.STONE.getDefaultState();
            int baseX = arenaChunkX * 16, baseZ = arenaChunkZ * 16;
            int y0 = arenaBaseY + 30;
            int count = 0;
            for (int layer = 0; layer < 18 && count < 4200; layer++) {
                for (int dx = 0; dx < 16 && count < 4200; dx++) {
                    for (int dz = 0; dz < 16 && count < 4200; dz++) {
                        sw.setBlockState(new BlockPos(baseX + dx, y0 + layer, baseZ + dz), stone);
                        count++;
                    }
                }
            }
        });
    }

    private void teleportNether(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (sp == null) return;
            ServerWorld nether = server.getWorld(World.NETHER);
            if (nether == null) return;
            sp.teleport(nether, 0.5, 100.0, 0.5, 0f, 0f);
        });
    }

    private void prepareFloodScenario(MinecraftClient client, ClientPlayerEntity player) {
        versionAtFlood = source.environmentVersion();
        var ps = FabricPlayerStateAdapter.capture(player);
        var profile = io.geopath3d.runtime.MinecraftPlayerProfiles.fromState(ps);
        floodPath = io.geopath3d.path.Path.of(List.of(
                new Vector3(centerX, centerY, centerZ),
                new Vector3(centerX - 3, centerY, centerZ)), profile, 1)
                .withValidation(io.geopath3d.validation.ValidationResult.ok(1));
        var keys = List.of(new io.geopath3d.runtime.ChunkKey(arenaChunkX, arenaChunkZ));
        floodHandleVersion = RegionVersion.captureForChunks(source, worldOf(client),
                String.valueOf(worldOf(client).getRegistryKey()), keys);
        floodCoverage = new io.geopath3d.runtime.ChunkCoverage(arenaBaseX - 4, arenaBaseX + 4,
                arenaBaseZ - 4, arenaBaseZ + 4, arenaBaseY - 3, arenaBaseY + 3,
                java.util.Map.of(new io.geopath3d.runtime.ChunkKey(arenaChunkX, arenaChunkZ),
                        io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED));
        event("captured flood baseline version " + versionAtFlood);
        floodChanges(client);
        event("flooding 4200 block changes");
    }

    private static ClientWorld worldOf(MinecraftClient client) { return client.world; }

    /** Kinds of all changes recorded since a version (evidence for the scenario detail). */
    private String kindsSince(long since) {
        var range = source.changesBetween(since);
        java.util.TreeSet<String> kinds = new java.util.TreeSet<>();
        for (var c : range.changes()) kinds.add(c.kind());
        return kinds + (range.complete() ? "" : " (incomplete: " + range.note() + ")");
    }

    protected void recordResult(MinecraftClient client) {
        p29RecordMetrics(client);
        results.add("{\"scenario\":\"" + NAMES[scenario] + "\",\"passed\":" + scenarioPassed
                + ",\"detail\":\"" + escape(scenarioDetail) + "\"}");
        event("RESULT " + NAMES[scenario] + " passed=" + scenarioPassed + " " + scenarioDetail);
    }

    protected void nextScenario(MinecraftClient client) {
        scenario++;
        if (scenario >= NAMES.length) finish(client, "done");
        else { phase = 0; stage = 0; }
    }

    protected void failScenario(MinecraftClient client, String why) {
        scenarioPassed = false;
        scenarioDetail = why;
        recordResult(client);
        nextScenario(client);
    }

    protected void finish(MinecraftClient client, String kind) {
        if (finished) return;
        finished = true;
        if (execution != null) execution.release();
        write(kind, client);
        if (!sessionManaged) client.scheduleStop();
    }

    // PHASE-29 session manager support: a harness can be started by the session manager
    // (reused within one JVM) and told NOT to schedule client shutdown when it finishes.
    private boolean sessionManaged;
    public boolean isSessionManaged() { return sessionManaged; }
    public void setSessionManaged(boolean v) { this.sessionManaged = v; }
    /** PHASE-29 session manager support. */
    public boolean isFinishedRun() { return finished; }
    /** PHASE-29: invoked by the session manager after this group's run finishes. */
    public void endSession() {
        releaseInputIfAny();
        writeMetricsStandalone();
    }
    protected void writeMetricsStandalone() {
        try {
            java.nio.file.Path p = java.nio.file.Path.of(outPath() + ".metrics.json");
            java.nio.file.Files.createDirectories(p.getParent());
            java.nio.file.Files.writeString(p, p29Metrics.toJsonObject());
        } catch (Exception ignored) { }
    }
    /** Starts a fresh run for a session (resets completion flags and scenario cursor). */
    public void startSessionRun() {
        finished = false; scenario = 0; phase = 0; ticks = 0; arenaBuilt = false;
        cleaning = false; setupTicks = 0; resetTicks = 0;
        p29CleanTicks = p29SetupTicks = p29CollectTicks = p29PlanWaitTicks = p29ExecTicks = 0;
        results.clear(); events.clear();
        p29LastRecordedScenario = -1;
        p29Metrics.clear();
        placed.clear();
        releaseInputIfAny();
    }

    private void releaseInputIfAny() { if (execution != null) execution.release(); }

    private void p29AccumulatePhase(int phaseBefore) {
        long dt = 1; // one client tick
        long used = (Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory());
        if (used > p29HeapPeak) p29HeapPeak = used;
        switch (phaseBefore) {
            case 1, 6 -> p29CleanTicks += dt;
            case 2 -> p29SetupTicks += dt;
            case 3 -> p29CollectTicks += dt;
            case 4 -> p29PlanWaitTicks += dt;
            case 5 -> p29ExecTicks += dt;
            default -> { }
        }
    }

    /** PHASE-29: record scenario metrics + isolation check at end of scenario. */
    protected void p29RecordMetrics(MinecraftClient client) {
        // If the subclass overrode recordResult without calling super, write() still flushes;
        // guard against double recording of the same scenario name at the end.
        if (p29LastRecordedScenario == scenario) return;
        p29LastRecordedScenario = scenario;
        boolean execIdle = execution == null || !execution.inputAdapter().isActive();
        boolean entitiesCleared = spawnedZombieCount() == 0 || scenario == NAMES.length - 1;
        // Only placed blocks and executor idleness are universal across harness subclasses
        boolean clean = placed.isEmpty() && execIdle;
        String detail = "placedLeft=" + placed.size() + " execInputActive=" + !execIdle;
        p29Metrics.add(new io.geopath3d.runtime.ScenarioPerfMetrics.Entry(
                NAMES[Math.min(scenario, NAMES.length - 1)], p29CleanTicks, p29SetupTicks, p29CollectTicks,
                p29PlanWaitTicks, p29ExecTicks, Math.max(0, ticks - p29ScenarioStartTick), p29HeapPeak,
                io.geopath3d.runtime.ScenarioPerfMetrics.currentGcTimeMs() - p29GcStart, clean, detail));
    }

    private int spawnedZombieCount() { return 0; }

    protected void write(String kind, MinecraftClient client) {
        String out = outPath();
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"ticks\": " + ticks + ",");
            w.println("  \"world\": \"" + (client.world == null ? "" : client.world.getRegistryKey()) + "\",");
            if (startPlayer != null)
                w.println("  \"start\": [" + startPlayer.x() + "," + startPlayer.y() + "," + startPlayer.z() + "],");
            if (client.player != null)
                w.println("  \"end\": [" + client.player.getX() + "," + client.player.getY() + "," + client.player.getZ() + "],");
            w.println("  \"results\": [");
            for (int i = 0; i < results.size(); i++)
                w.println("    " + results.get(i) + (i + 1 < results.size() ? "," : ""));
            w.println("  ],");
            w.println("  \"metrics\": " + p29Metrics.toJsonObject() + ",");
            w.println("  \"events\": [");
            for (int i = 0; i < events.size(); i++)
                w.println("    \"" + escape(events.get(i)) + "\"" + (i + 1 < events.size() ? "," : ""));
            w.println("  ]");
            w.println("}");
        } catch (Exception e) {
            try { java.nio.file.Files.writeString(java.nio.file.Path.of(out + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
    }

    protected static String escape(String s) { return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\""); }
    protected static String fmt(double x, double y, double z) { return "(" + x + "," + y + "," + z + ")"; }
    protected static double round(double v) { return Math.round(v * 1000.0) / 1000.0; }
}
