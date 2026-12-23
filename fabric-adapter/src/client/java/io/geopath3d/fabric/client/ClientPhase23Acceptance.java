package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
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
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.world.World;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-23 real-client runtime recovery acceptance (-Dgeopath3d.phase23=1).
 *
 * Drives the real Minecraft 1.21.1 Fabric client through world changes during execution and
 * checks the full loop: invalidation -> input released -> real-state recovery (rest / braking /
 * safe landing) -> fresh snapshot -> replan -> revalidation -> real execution -> arrival, plus
 * safe failure when recovery cannot be proven (retry exhaustion, manual takeover, world switch,
 * unload during planning, blocked goal).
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
    private ReplanFailureReason failureAtStart;
    private int execTicks;
    private long quietVersion = -1;
    private int quietTicks;
    private boolean eventInjected, planningEventInjected, manualInjected;
    private int changeCount;
    private int recoveryObservedTicks;
    private long maxRecoveryTicks;
    private String lastRecoveryState = "";
    private boolean worldSwitched;
    // PHASE-23 per-tick prediction records split by generation (pre-invalidation / post-replan)
    private int preTicks, postTicks;
    private double preMaxPos, preMaxVel, postMaxPos, postMaxVel;
    private long generationBefore = -1, generationAfter = -1;
    // PHASE-23 runtime timing metrics (real client ticks)
    private long recoveryStartNanos, firstRecoveryTick, lastRecoveryTick, maxTickNanos;
    private long totalTickNanos, tickSamples;
    private int maxRecoveryObservedTicks;
    private int replanCount, retryExhaustedCount, staleGenerationCount;

    @Override
    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            if (execution != null && service != null) execution.setRecoveryService(service);
            recEpisodesAtStart = execution == null ? 0 : execution.recoveryEpisodes();
            recResumesAtStart = execution == null ? 0 : execution.recoveryResumes();
            failureAtStart = execution == null ? null : execution.lastRecoveryFailure();
            execTicks = 0;
            quietVersion = -1; quietTicks = 0;
            eventInjected = false; planningEventInjected = false; manualInjected = false;
            changeCount = 0; recoveryObservedTicks = 0; maxRecoveryTicks = 0; lastRecoveryState = "";
            worldSwitched = false;
            preTicks = 0; postTicks = 0; preMaxPos = 0; preMaxVel = 0; postMaxPos = 0; postMaxVel = 0;
            generationBefore = -1; generationAfter = -1;
            recoveryStartNanos = 0; firstRecoveryTick = -1; lastRecoveryTick = -1; maxTickNanos = 0;
            totalTickNanos = 0; tickSamples = 0; maxRecoveryObservedTicks = 0;
            replanCount = 0; retryExhaustedCount = 0; staleGenerationCount = 0;
            buildStructure(client, player);
            goal = goalFor();
            return;
        }
        long v = source.environmentVersion();
        if (v != quietVersion) { quietVersion = v; quietTicks = 0; } else quietTicks++;
        if (setupTicks < 12 || quietTicks < 25) return;
        beginPlan(client, player);
    }

    private Vector3 goalFor() {
        return switch (scenario) {
            case 4 -> new Vector3(centerX + 4.5, centerY, centerZ);
            default -> new Vector3(centerX + 4.5, centerY, centerZ);
        };
    }

    private void buildStructure(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 1 -> { // ice corridor from dx=2 onward (then becomes stone)
                for (int dx = 2; dx <= 8; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        replaceFloor(client, arenaX(dx), arenaZ(dz), Blocks.PACKED_ICE.getDefaultState());
            }
            case 4 -> { // stone floor with a slab step at dx=2 (geometry fixed, only material changes)
                for (int dz = -2; dz <= 2; dz++)
                    placeBlock(client, arenaX(2), arenaY(), arenaZ(dz), "stone");
            }
            case 5 -> { // wall on the corridor at dx=2, gap at dz=2
                for (int dz = -2; dz <= 1; dz++)
                    for (int dy = 0; dy <= 1; dy++)
                        placeBlock(client, arenaX(2), arenaY() + dy, arenaZ(dz), "stone");
            }
            case 6 -> { // wall that the initial path detours around; removed during execution
                for (int dz = -2; dz <= 2; dz++)
                    for (int dy = 0; dy <= 1; dy++)
                        placeBlock(client, arenaX(2), arenaY() + dy, arenaZ(dz), "stone");
            }
            case 13 -> { // goal blocked mid-run
                for (int dx = 4; dx <= 5; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        for (int dy = 0; dy <= 2; dy++)
                            placeBlock(client, arenaX(dx), arenaY() + dy, arenaZ(dz), "stone");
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
            if (firstRecoveryTick < 0) { firstRecoveryTick = execTicks; recoveryStartNanos = System.nanoTime(); }
            recoveryObservedTicks++;
            lastRecoveryState = execution.recoveryState().name();
            maxRecoveryTicks = Math.max(maxRecoveryTicks, recoveryObservedTicks);
            if (execution.recoveryState() == RecoveryState.PLANNING && !planningEventInjected) {
                planningEventInjected = true;
                switch (scenario) {
                    case 8 -> {
                        refreshChunk(client, arenaChunkX, arenaChunkZ);
                        event("chunk refresh during recovery planning");
                    }
                    case 9 -> {
                        unloadChunk(client, arenaChunkX + 1, arenaChunkZ);
                        event("chunk unload during recovery planning");
                    }
                    default -> { }
                }
            }
        }
        if (!recovering && execution.state() == NavigationExecutionController.State.RUNNING && stage == 0) {
            // inject the scenario's world change once the real path is under way
            if (execTicks >= 4 && !eventInjected) {
                eventInjected = true;
                stage = 1;
                injectChange(client, player);
            }
        }
        if (execution.isRecovering() && execution.recoveryState() == RecoveryState.PLANNING && scenario == 10) {
            // keep changing the world during recovery to force retry exhaustion
            changeCount++;
            replaceFloor(client, arenaX(2 + (changeCount % 4)), arenaZ(0),
                    (changeCount % 2 == 0) ? Blocks.PACKED_ICE.getDefaultState() : Blocks.STONE.getDefaultState());
        }
        if (execution.isRecovering() && !manualInjected && scenario == 11 && execTicks >= 3) {
            manualInjected = true;
            KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
            event("pressed real W key during recovery");
        }
        if (execution.isRecovering() && scenario == 12 && !worldSwitched) {
            worldSwitched = true;
            teleportNether(client);
            event("world switch during recovery");
        }
        long tickStart = System.nanoTime();
        boolean active = execution.tick(player, world);
        long tickNanos = System.nanoTime() - tickStart;
        totalTickNanos += tickNanos; tickSamples++;
        maxTickNanos = Math.max(maxTickNanos, tickNanos);
        if (recovering && execution.recoveryState() == RecoveryState.PLANNING) replanCount++;
        if (recovering && execution.recoveryState() == RecoveryState.REPLAN_FAILED) retryExhaustedCount++;
        if (execution.lastRecoveryFailure() != null) retryExhaustedCount++;
        recordPredictionTick(player);
        if (scenario == 11 && manualInjected && !execution.isRecovering()) {
            KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
        }
        if (!active) evaluateEnd(client);
    }

    /**
     * PHASE-23 per-tick calibration of the executed action trajectory, split into the original
     * plan (pre-invalidation) and the replanned path (post-resume) so the two error sets are
     * never mixed. Prediction = the validated action sample the controller is executing.
     */
    private void recordPredictionTick(ClientPlayerEntity player) {
        if (execution.state() != NavigationExecutionController.State.RUNNING) return;
        var ctl = execution.controller();
        var action = ctl.currentAction();
        if (action == null) return;
        int idx = Math.min(Math.max(0, ctl.actionTick()), action.trajectory().samples().size() - 1);
        var sample = action.trajectory().samples().get(idx);
        double ep = Math.hypot(player.getX() - sample.position().x(), player.getZ() - sample.position().z());
        double ev = player.getVelocity().distanceTo(new net.minecraft.util.math.Vec3d(
                sample.velocity().x(), sample.velocity().y(), sample.velocity().z()));
        boolean after = execution.recoveryResumes() > recResumesAtStart;
        if (!after) {
            preTicks++;
            preMaxPos = Math.max(preMaxPos, ep);
            preMaxVel = Math.max(preMaxVel, ev);
            if (generationBefore < 0) generationBefore = execution.controller().handle() == null ? -1 : 0;
        } else {
            postTicks++;
            postMaxPos = Math.max(postMaxPos, ep);
            postMaxVel = Math.max(postMaxVel, ev);
            if (generationAfter < 0) generationAfter = execution.recoveryGeneration();
        }
    }

    private void injectChange(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 0, 12 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.PACKED_ICE.getDefaultState());
            case 1 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.STONE.getDefaultState());
            case 2 -> { // material directly under the player's feet
                int fx = (int) Math.floor(player.getX()), fz = (int) Math.floor(player.getZ());
                replaceFloor(client, fx, fz, Blocks.PACKED_ICE.getDefaultState());
            }
            case 3 -> replaceFloor(client, arenaX(3), arenaZ(0), Blocks.PACKED_ICE.getDefaultState());
            case 4 -> placeBlock(client, arenaX(3), arenaY(), arenaZ(0), "stone");
            case 5 -> { // remove the wall
                for (int dz = -2; dz <= 2; dz++)
                    for (int dy = 0; dy <= 1; dy++)
                        removeBlock(client, arenaX(2), arenaY() + dy, arenaZ(dz));
            }
            case 6 -> placeBlock(client, arenaX(3), arenaY(), arenaZ(8), "stone"); // far outside corridor
            case 13 -> { // block the remaining path to the goal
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

    @Override
    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        boolean released = !execution.inputAdapter().isActive();
        int episodes = execution.recoveryEpisodes() - recEpisodesAtStart;
        int resumes = execution.recoveryResumes() - recResumesAtStart;
        ReplanFailureReason failure = execution.lastRecoveryFailure();
        boolean newFailure = failure != null && failure != failureAtStart;
        boolean arrived = st == NavigationExecutionController.State.ARRIVED;
        event("ended state=" + st + " released=" + released + " episodes=" + episodes + " resumes=" + resumes
                + " failure=" + failure + " note=" + execution.status());
        switch (scenario) {
            case 0, 1, 2, 3, 4, 5, 8, 12 -> {
                boolean pass = arrived && released && episodes >= 1 && resumes >= 1 && !newFailure;
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " released=" + released + " episodes=" + episodes
                        + " resumes=" + resumes + " failure=" + failure + " note=" + execution.status()
                        + " preTicks=" + preTicks + " preMaxPos=" + round(preMaxPos) + " preMaxVel=" + round(preMaxVel)
                        + " postTicks=" + postTicks + " postMaxPos=" + round(postMaxPos) + " postMaxVel=" + round(postMaxVel)
                        + " genAfter=" + generationAfter + " recoveryTicks=" + recoveryObservedTicks
                        + " maxRecoveryTicks=" + maxRecoveryTicks
                        + " tickAvgMs=" + round(tickSamples == 0 ? 0 : totalTickNanos / 1e6 / tickSamples)
                        + " tickMaxMs=" + round(maxTickNanos / 1e6)
                        + " staleGenerations=" + execution.recoveryStaleGenerations()
                        + " recoveryCount=" + execution.recoveryEpisodes();
            }
            case 6 -> { // outside-corridor change must not trigger any recovery
                boolean pass = arrived && released && episodes == 0 && resumes == 0;
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " released=" + released + " episodes=" + episodes
                        + " resumes=" + resumes;
            }
            case 7 -> { // refresh during planning: old result rejected, then recovered and arrived
                boolean pass = arrived && released && episodes >= 1 && resumes >= 1 && !newFailure;
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " released=" + released + " episodes=" + episodes
                        + " resumes=" + resumes + " failure=" + failure + " note=" + execution.status()
                        + " preTicks=" + preTicks + " preMaxPos=" + round(preMaxPos) + " preMaxVel=" + round(preMaxVel)
                        + " postTicks=" + postTicks + " postMaxPos=" + round(postMaxPos) + " postMaxVel=" + round(postMaxVel)
                        + " genAfter=" + generationAfter + " recoveryTicks=" + recoveryObservedTicks
                        + " maxRecoveryTicks=" + maxRecoveryTicks
                        + " tickAvgMs=" + round(tickSamples == 0 ? 0 : totalTickNanos / 1e6 / tickSamples)
                        + " tickMaxMs=" + round(maxTickNanos / 1e6)
                        + " staleGenerations=" + execution.recoveryStaleGenerations()
                        + " recoveryCount=" + execution.recoveryEpisodes();
            }
            case 9, 10, 13 -> { // unload / continuous changes / blocked goal: explicit failure, no input
                boolean pass = !arrived && released && episodes >= 1 && newFailure
                        && (failure == ReplanFailureReason.REPLAN_RETRY_EXHAUSTED
                        || failure == ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION
                        || failure == ReplanFailureReason.NO_SAFE_BRAKING_ROUTE
                        || failure == ReplanFailureReason.SNAPSHOT_CHANGED_DURING_PLANNING
                        || failure == ReplanFailureReason.WORLD_VERSION_UNRELIABLE
                        || failure == ReplanFailureReason.PLAYER_STATE_UNSTABLE);
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " released=" + released + " episodes=" + episodes
                        + " failure=" + failure + " detail=" + execution.lastRecoveryFailureDetail();
            }
            case 11 -> { // manual takeover: recovery must not resume control
                boolean pass = released && (newFailure && failure == ReplanFailureReason.MANUAL_TAKEOVER
                        || st == NavigationExecutionController.State.STOPPED);
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " released=" + released + " episodes=" + episodes
                        + " failure=" + failure + " detail=" + execution.lastRecoveryFailureDetail();
            }
            default -> { scenarioPassed = false; scenarioDetail = "unhandled"; }
        }
        recordResult(client);
        nextScenario(client);
    }
}
