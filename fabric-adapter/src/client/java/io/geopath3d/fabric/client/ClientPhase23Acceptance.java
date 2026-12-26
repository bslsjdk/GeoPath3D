package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RecoveryState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.ReplanFailureReason;
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.network.packet.s2c.play.UnloadChunkS2CPacket;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.world.World;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-23 real-client runtime recovery acceptance (-Dgeopath3d.phase23=1).
 *
 * Runs inside the real Minecraft 1.21.1 Fabric client. Every scenario starts from a real
 * planned action path, injects a real world change during execution (server block change,
 * real ChunkDataS2CPacket refresh, real UnloadChunkS2CPacket, real W key, real dimension
 * teleport) and checks the full loop: invalidation -> input released -> real-state recovery
 * (rest / validated braking / safe landing) -> fresh snapshot -> replan -> revalidation ->
 * real execution -> arrival, or an explicit safe failure with the concrete reason.
 *
 *  0 stone_to_ice_replan            material change ahead -> replan -> arrive
 *  1 ice_to_stone_replan            ice corridor becomes stone -> replan -> arrive
 *  2 feet_material_change           material under the player's feet -> brake/replan -> arrive
 *  3 material_no_geometry_change    slab step fixed, floor material changes -> replan -> arrive
 *  4 obstacle_added_replan          2-high wall appears ahead -> replan around -> arrive
 *  5 obstacle_removed_replan        step block removed ahead -> replan -> arrive
 *  6 outside_corridor_no_replan     change far outside the path corridor -> no recovery
 *  7 refresh_during_planning        real chunk refresh while planning -> old plan rejected -> arrive
 *  8 unload_during_planning         real chunk unload while planning -> explicit failure, no input
 *  9 continuous_changes_retry_exhausted continuous changes -> retry exhaustion, no input
 * 10 manual_takeover_no_resume      real W key during recovery -> manual takeover, no resume
 * 11 world_switch_no_write          real dimension change during recovery -> abort, no input
 * 12 replan_arrive                  normal replan (ice ahead) -> arrive
 * 13 replan_fail_release            remaining path blocked -> explicit failure, released
 */
public final class ClientPhase23Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase23") != null; }

    public ClientPhase23Acceptance() {
        NAMES = new String[]{
                "stone_to_ice_replan", "ice_to_stone_replan", "feet_material_change",
                "material_no_geometry_change", "obstacle_added_replan", "obstacle_removed_replan",
                "outside_corridor_no_replan", "refresh_during_planning", "unload_during_planning",
                "continuous_changes_retry_exhausted", "manual_takeover_no_resume",
                "world_switch_no_write", "replan_arrive", "replan_fail_release"
        };
    }

    @Override protected boolean isEnabled() { return enabled(); }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase23.out", "phase23.json"); }

    private final List<BlockPos> floorReplacements = new ArrayList<>();
    private int recEpisodesAtStart, recResumesAtStart;
    private int planAttempts;
    private ReplanFailureReason failureAtStart;
    private int failCountAtStart;
    private int execTicks;
    private long quietVersion = -1;
    private int quietTicks;
    private boolean eventInjected, planningEventInjected, manualInjected, worldSwitched;
    private boolean unloadedPathChunk;
    private int changeCount;
    private int recoveryObservedTicks;
    private long maxRecoveryTicks;
    private long maxTickNanos, totalTickNanos;
    private int tickSamples;
    private int staleGenerations;
    // per-tick prediction records split by generation (pre-invalidation / post-replan)
    private int preTicks, postTicks;
    private double preMaxPos, preMaxVel, postMaxPos, postMaxVel;
    private long generationAfter = -1;

    @Override
    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            if (execution != null && service != null) {
                execution.setRecoveryService(service);
                // PHASE-33: recovery replanning goes through FabricNavigationService.submitDynamic,
                // which REJECTS with "dynamic observation source not initialized" when no source
                // is registered. Phase23 never created one (every dynamic replan failed with
                // REPLAN_RETRY_EXHAUSTED). Register the same source on both service and execution.
                io.geopath3d.fabric.FabricEntityObservationSource src =
                        new io.geopath3d.fabric.FabricEntityObservationSource(3, 900, 0.02);
                if (client.player != null) src.registerSelf(client.player.getUuid());
                execution.setEntityObservationSource(src);
                service.setEntityObservationSource(src);
            }
            planAttempts = 0;
            recEpisodesAtStart = execution == null ? 0 : execution.recoveryEpisodes();
            recResumesAtStart = execution == null ? 0 : execution.recoveryResumes();
            failureAtStart = execution == null ? null : execution.lastRecoveryFailure();
            failCountAtStart = execution == null ? 0 : execution.recoveryFailureCount();
            execTicks = 0;
            quietVersion = -1; quietTicks = 0;
            eventInjected = false; planningEventInjected = false; manualInjected = false; worldSwitched = false;
            unloadedPathChunk = false;
            changeCount = 0; recoveryObservedTicks = 0; maxRecoveryTicks = 0;
            maxTickNanos = 0; totalTickNanos = 0; tickSamples = 0; staleGenerations = 0;
            preTicks = 0; postTicks = 0; preMaxPos = 0; preMaxVel = 0; postMaxPos = 0; postMaxVel = 0;
            generationAfter = -1;
            if (client.getServer() != null) {
                var server = client.getServer();
                server.execute(() -> {
                    var sw = server.getOverworld();
                    if (sw == null) return;
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_MOB_SPAWNING).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.RANDOM_TICK_SPEED).set(0, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_FIRE_TICK).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_WEATHER_CYCLE).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_DAYLIGHT_CYCLE).set(false, server);
                    sw.setTimeOfDay(6000);
                    // PHASE-34: the recovery observation source (3,900,0.02) also sees natural
                    // passive mobs / bats in the arena ROI. A wandering mob on the path made the
                    // dynamic recovery plan fail ("collides ... action=WALK"), and a mob pushing
                    // the standing player made it fail with PLAYER_STATE_UNSTABLE ("player moved
                    // during planning") in run 51904938336. Discard ambient mobs at the scenario
                    // boundary (Phase23 spawns none of its own).
                    var box = new net.minecraft.util.math.Box(centerX - 14, centerY - 4, centerZ - 14,
                            centerX + 14, centerY + 8, centerZ + 14);
                    for (var e : sw.getOtherEntities(null, box)) {
                        if (e instanceof net.minecraft.entity.mob.MobEntity
                                || e instanceof net.minecraft.entity.passive.PassiveEntity) e.discard();
                    }
                });
            }
            if (scenario == 0) flattenRecoveryRegion(client);
            buildStructure(client, player);
            goal = goalFor();
            return;
        }
        long v = source.environmentVersion();
        if (v != quietVersion) { quietVersion = v; quietTicks = 0; } else quietTicks++;
        // PHASE-33: the first scenario runs right after joining a freshly generated world; the
        // initial chunk load/lighting keeps bumping the environment version well after the
        // arena chunk itself is quiet (observed resetTicks=764 in run 51832159972), which made
        // the recovery publish check fail with R_start != R_publish. Require a longer global
        // quiet window for the first scenario only.
        if (setupTicks < 12 || quietTicks < (scenario == 0 ? 80 : 25)) return;
        beginPlan(client, player);
    }

    /**
     * PHASE-33: the recovery snapshot spans [player-4, goal+4] and the path chunk scope adds a
     * margin, which reaches ~12 blocks east of the arena centre while the shared arena only
     * clears 6 blocks. Natural terrain there (flowing water, leaves) kept changing the chunk
     * versions during recovery planning (run 51836485549: chunk version 41103 -> 45204 in one
     * attempt), so the recovery publish check failed with R_start != R_publish. Flatten the
     * whole recovery region to stone floor + air so the only world change is the scenario's
     * own injected one.
     */
    private void flattenRecoveryRegion(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        final int bx = arenaBaseX, by = arenaBaseY, bz = arenaBaseZ;
        server.execute(() -> {
            var w = server.getOverworld();
            if (w == null) return;
            var stone = Blocks.STONE.getDefaultState();
            var air = Blocks.AIR.getDefaultState();
            for (int dx = -8; dx <= 12; dx++)
                for (int dz = -8; dz <= 8; dz++) {
                    for (int dy = 0; dy <= 6; dy++)
                        w.setBlockState(new BlockPos(bx + dx, by + dy, bz + dz), air);
                    for (int dy = -1; dy >= -4; dy--)
                        w.setBlockState(new BlockPos(bx + dx, by + dy, bz + dz), stone);
                }
        });
    }

    private Vector3 goalFor() {
        return switch (scenario) {
            case 4 -> new Vector3(centerX + 5.5, centerY, centerZ);
            default -> new Vector3(centerX + 4.5, centerY, centerZ);
        };
    }

    private void buildStructure(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 1 -> { // ice corridor from dx=2 onward (becomes stone during execution)
                for (int dx = 2; dx <= 8; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        replaceFloor(client, arenaX(dx), arenaZ(dz), Blocks.PACKED_ICE.getDefaultState());
            }
            case 3 -> { // 1-high slab step at dx=2: geometry fixed, only floor material changes
                for (int dz = -2; dz <= 2; dz++)
                    placeBlock(client, arenaX(2), arenaY(), arenaZ(dz), "stone");
            }
            case 5 -> { // single step block at dx=3 (removed during execution)
                placeBlock(client, arenaX(3), arenaY(), arenaZ(0), "stone");
            }
            default -> { }
        }
    }

    private void replaceFloor(MinecraftClient client, int x, int z, BlockState state) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        BlockPos pos = new BlockPos(x, arenaY() - 1, z);
        floorReplacements.add(pos);
        server.execute(() -> {
            var w = server.getOverworld();
            if (w != null) w.setBlockState(pos, state);
        });
    }

    @Override
    protected void clearPlaced(MinecraftClient client) {
        if (client.getServer() != null && !floorReplacements.isEmpty()) {
            var server = client.getServer();
            List<BlockPos> copy = new ArrayList<>(floorReplacements);
            floorReplacements.clear();
            server.execute(() -> {
                var w = server.getOverworld();
                if (w == null) return;
                var stone = Blocks.STONE.getDefaultState();
                for (BlockPos pos : copy) w.setBlockState(pos, stone);
            });
        }
        super.clearPlaced(client);
    }

    @Override
    protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        boolean done = collection.collectSlice(512);
        if (!done) {
            if (collection.inconsistency() != null) beginPlan(client, player);
            return;
        }
        phase = 4;
        submitPlan(client);
    }

    @Override
    protected void submitPlan(MinecraftClient client) {
        service.submitRequired(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        // a live chunk/version update racing the initial collection is transient:
                        // re-collect and plan again (bounded), like the earlier acceptance flow
                        int attempts = ++planAttempts;
                        boolean transientRace = attempts < 4 && accepted.note() != null
                                && (accepted.note().contains("live region version")
                                || accepted.note().contains("newer request"));
                        if (transientRace) { beginPlan(client, client.player); return; }
                        failScenario(client, "not-usable:" + accepted.status() + ":" + accepted.note());
                        return;
                    }
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + ok + " " + execution.status() + " goal="
                            + fmt(accepted.path().goal().x(), accepted.path().goal().y(), accepted.path().goal().z()));
                    if (!ok) { failScenario(client, "start-rejected"); return; }
                    execTicks = 0;
                    phase = 5;
                }));
    }

    @Override
    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        if (execTicks > 3600) { failScenario(client, "exec-timeout"); return; }
        boolean recovering = execution.isRecovering();
        if (recovering) {
            recoveryObservedTicks++;
            maxRecoveryTicks = Math.max(maxRecoveryTicks, recoveryObservedTicks);
            if (execution.recoveryState() == RecoveryState.PLANNING && !planningEventInjected) {
                planningEventInjected = true;
                if (scenario == 7) {
                    refreshChunk(client, arenaChunkX, arenaChunkZ);
                    event("chunk refresh during recovery planning");
                } else if (scenario == 8) {
                    unloadChunk(client, arenaChunkX + 1, arenaChunkZ);
                    unloadedPathChunk = true;
                    event("chunk unload during recovery planning");
                }
            }
        }
        if (!recovering && execution.state() == NavigationExecutionController.State.RUNNING && !eventInjected
                && execTicks >= 4) {
            eventInjected = true;
            injectChange(client, player);
        }
        if (recovering && scenario == 9) {
            // keep changing the world in the path corridor while the recovery is PLANNING (not
            // while it collects the snapshot) so the snapshot can complete and every planned
            // result's R_publish differs from R_start: the bounded retry then exhausts. Changing
            // on every recovery tick (including SNAPSHOT_REFRESH) made the collector restart
            // forever and the scenario hit exec-timeout instead of retry exhaustion.
            if (execution.recoveryState() == RecoveryState.PLANNING) {
                changeCount++;
                replaceFloor(client, arenaX(3), arenaZ(0),
                        (changeCount % 2 == 0) ? Blocks.PACKED_ICE.getDefaultState() : Blocks.STONE.getDefaultState());
            }
        }
        if (recovering && execTicks % 100 == 0) {
            event("recovering tick=" + execTicks + " state=" + execution.recoveryState()
                    + " status=" + execution.status());
        }
        if (recovering && !manualInjected && scenario == 10 && execTicks >= 3) {
            manualInjected = true;
            KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
            event("pressed real W key during recovery");
        }
        if (recovering && scenario == 11 && !worldSwitched) {
            worldSwitched = true;
            teleportNether(client);
            event("world switch during recovery");
        }
        long tickStart = System.nanoTime();
        boolean active = execution.tick(player, world);
        long tickNanos = System.nanoTime() - tickStart;
        totalTickNanos += tickNanos; tickSamples++;
        maxTickNanos = Math.max(maxTickNanos, tickNanos);
        staleGenerations = Math.max(staleGenerations, execution.recoveryStaleGenerations());
        recordPredictionTick(player);
        if (scenario == 10 && manualInjected && !execution.isRecovering()) {
            KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
        }
        if (!active) evaluateEnd(client);
    }

    /**
     * Per-tick calibration of the executed action trajectory, split into the original plan
     * (pre-invalidation) and the replanned path (post-resume) so the two error sets never mix.
     */
    private void recordPredictionTick(ClientPlayerEntity player) {
        if (execution.state() != NavigationExecutionController.State.RUNNING) return;
        var ctl = execution.controller();
        var action = ctl.currentAction();
        if (action == null) return;
        // execution.tick() issues the control for the NEXT movement tick (END_CLIENT_TICK runs
        // after this tick's player movement), so the real player's current position/velocity
        // matches sample[actionTick-1] (the state produced by the controls consumed so far).
        int idx = Math.min(Math.max(0, ctl.actionTick() - 1), action.trajectory().samples().size() - 1);
        var sample = action.trajectory().samples().get(idx);
        double ep = Math.hypot(player.getX() - sample.position().x(), player.getZ() - sample.position().z());
        double ev = player.getVelocity().distanceTo(new net.minecraft.util.math.Vec3d(
                sample.velocity().x(), sample.velocity().y(), sample.velocity().z()));
        boolean after = execution.recoveryResumes() > recResumesAtStart;
        if (!after) {
            preTicks++;
            preMaxPos = Math.max(preMaxPos, ep);
            preMaxVel = Math.max(preMaxVel, ev);
        } else {
            postTicks++;
            postMaxPos = Math.max(postMaxPos, ep);
            postMaxVel = Math.max(postMaxVel, ev);
            if (generationAfter < 0) generationAfter = execution.lastRecoveryGeneration();
        }
    }

    private void injectChange(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 0, 7, 8, 9, 10, 11, 12 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.PACKED_ICE.getDefaultState());
            case 1 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.STONE.getDefaultState());
            case 2 -> replaceFloor(client, (int) Math.floor(player.getX()), (int) Math.floor(player.getZ()),
                    Blocks.PACKED_ICE.getDefaultState());
            case 3 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.PACKED_ICE.getDefaultState());
            case 4 -> {
                placeBlock(client, arenaX(3), arenaY(), arenaZ(0), "stone");
                placeBlock(client, arenaX(3), arenaY() + 1, arenaZ(0), "stone");
            }
            case 5 -> removeBlock(client, arenaX(3), arenaY(), arenaZ(0));
            case 6 -> placeBlock(client, arenaX(3), arenaY(), arenaZ(8), "stone"); // far outside corridor
            case 13 -> {
                for (int dx = 2; dx <= 4; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        for (int dy = 0; dy <= 2; dy++)
                            placeBlock(client, arenaX(dx), arenaY() + dy, arenaZ(dz), "stone");
            }
            default -> { }
        }
        event("injected change for scenario " + scenario + " at exec tick " + execTicks);
    }

    private void removeBlock(MinecraftClient client, int x, int y, int z) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        BlockPos pos = new BlockPos(x, y, z);
        server.execute(() -> {
            var w = server.getOverworld();
            if (w != null) w.setBlockState(pos, Blocks.AIR.getDefaultState());
        });
    }

    private void unloadChunk(MinecraftClient client, int cx, int cz) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (sp != null) sp.networkHandler.sendPacket(new UnloadChunkS2CPacket(new ChunkPos(cx, cz)));
        });
    }

    private void teleportNether(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(client.player.getUuid());
            if (sp == null) return;
            var nether = server.getWorld(World.NETHER);
            if (nether != null) sp.teleport(nether, 0.5, 100.0, 0.5, 0f, 0f);
        });
    }

    private static double round6(double v) { return Math.round(v * 1_000_000.0) / 1_000_000.0; }

    @Override
    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        boolean released = !execution.inputAdapter().isActive();
        int episodes = execution.recoveryEpisodes() - recEpisodesAtStart;
        int resumes = execution.recoveryResumes() - recResumesAtStart;
        ReplanFailureReason failure = execution.lastRecoveryFailure();
        // PHASE-33: a recovery failure is "new" when the failure COUNT grew in this scenario.
        // Comparing only the last failure enum made a scenario fail when it repeated the
        // previous scenario's failure reason (e.g. replan_arrive then replan_fail_release).
        boolean newFailure = failure != null && execution.recoveryFailureCount() > failCountAtStart;
        boolean arrived = st == NavigationExecutionController.State.ARRIVED;
        String metrics = " episodes=" + episodes + " resumes=" + resumes + " failure=" + failure
                + " detail=" + execution.lastRecoveryFailureDetail()
                + " preTicks=" + preTicks + " preMaxPos=" + round6(preMaxPos) + " preMaxVel=" + round6(preMaxVel)
                + " postTicks=" + postTicks + " postMaxPos=" + round6(postMaxPos) + " postMaxVel=" + round6(postMaxVel)
                + " genAfter=" + generationAfter + " recoveryTicks=" + recoveryObservedTicks
                + " maxRecoveryTicks=" + maxRecoveryTicks
                + " tickAvgMs=" + round(tickSamples == 0 ? 0 : totalTickNanos / 1e6 / tickSamples)
                + " tickMaxMs=" + round(maxTickNanos / 1e6)
                + " staleGenerations=" + staleGenerations
                + " recoveryCount=" + (execution.recoveryEpisodes() - recEpisodesAtStart);
        event("ended state=" + st + " released=" + released + metrics);
        if (unloadedPathChunk) {
            // restore the real client chunk that the unload scenario removed so the next
            // scenarios plan against the full arena again
            refreshChunk(client, arenaChunkX + 1, arenaChunkZ);
            unloadedPathChunk = false;
        }
        switch (scenario) {
            case 0, 1, 2, 3, 4, 5, 7, 12 -> {
                scenarioPassed = arrived && released && episodes >= 1 && resumes >= 1 && !newFailure;
                scenarioDetail = "state=" + st + " released=" + released + metrics;
            }
            case 6 -> {
                scenarioPassed = arrived && released && episodes == 0 && resumes == 0;
                scenarioDetail = "state=" + st + " released=" + released + metrics;
            }
            case 8, 9, 13 -> {
                scenarioPassed = !arrived && released && episodes >= 1 && newFailure
                        && (failure == ReplanFailureReason.REPLAN_RETRY_EXHAUSTED
                        || failure == ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION
                        || failure == ReplanFailureReason.NO_SAFE_BRAKING_ROUTE
                        || failure == ReplanFailureReason.SNAPSHOT_CHANGED_DURING_PLANNING
                        || failure == ReplanFailureReason.WORLD_VERSION_UNRELIABLE
                        || failure == ReplanFailureReason.PLAYER_STATE_UNSTABLE
                        || failure == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES);
                scenarioDetail = "state=" + st + " released=" + released + metrics;
            }
            case 10 -> {
                scenarioPassed = released && episodes >= 1 && newFailure
                        && (failure == ReplanFailureReason.MANUAL_TAKEOVER
                        || st == NavigationExecutionController.State.STOPPED);
                scenarioDetail = "state=" + st + " released=" + released + metrics;
            }
            case 11 -> {
                scenarioPassed = !arrived && released && episodes >= 1 && newFailure
                        && (failure == ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION
                        || failure == ReplanFailureReason.MANUAL_TAKEOVER);
                scenarioDetail = "state=" + st + " released=" + released + metrics;
            }
            default -> { scenarioPassed = false; scenarioDetail = "unhandled"; }
        }
        recordResult(client);
        nextScenario(client);
    }
}
