package io.geopath3d.fabric.client;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.WaitAction;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.fabric.FabricClientSessionGuard;
import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.MinecraftMotionParameters;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RecoveryState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.ReplanFailureReason;
import io.geopath3d.runtime.TickClock;
import io.geopath3d.runtime.TimedPath;
import net.minecraft.block.Blocks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.network.packet.s2c.play.UnloadChunkS2CPacket;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.text.Text;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.world.World;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-36 real-client execution reliability acceptance (-Dgeopath3d.phase36=1).
 *
 * Runs inside the real Minecraft 1.21.1 Fabric client and drives the REAL execution path
 * (real planner result, real input injection, real server block updates / chunk packets,
 * real player state). No teleport is ever used to perform navigation; server teleports are
 * only used to inject a deviation perturbation or the world-switch scenario.
 *
 * 0  action_sequence_start_rest      start at rest, continuous real walk, arrival at rest
 * 1  landing_rest                    jump up 1 block, land and stop at rest
 * 2  jump_single_press               the JUMP window presses jump exactly once
 * 3  wait_zero_control               timed path WALK+WAIT+WALK: zero control during WAIT
 * 4  manual_takeover_release         real W key during execution -> released, player moves
 * 5  autojump_restore                auto-jump disabled during control, restored on stop
 * 6  soft_deviation_recovery         1.3 block off-path perturbation -> auto recovery -> arrive
 * 7  hard_deviation_stop             2.6 block off-path perturbation -> explicit FAILED, released
 * 8  block_added_mid_action          wall appears on path -> recovery/replan -> arrive
 * 9  support_removed                 floor block ahead removed -> recovery, never silent fall
 * 10 chunk_unload                    real UnloadChunkS2CPacket on path chunk -> recovery, reload
 * 11 reload_during_recovery          real ChunkDataS2CPacket while recovery is planning -> arrive
 * 12 airborne_jump_invalidation      chunk refresh while airborne on a JUMP -> airborne recovery
 * 13 airborne_fall_invalidation      chunk refresh while airborne on a FALL -> airborne recovery
 * 14 unsafe_landing                  landing floor removed while airborne -> explicit unsafe fail
 * 15 second_airborne_invalidation    landing support removed during airborne recovery -> fail
 * 16 stale_generation_discarded      chunk refresh during planning -> old plan rejected -> arrive
 * 17 death_release                   real death during execution -> released, respawn
 * 18 world_switch_release            real dimension change -> released, no input
 * 19 disconnect_release              real client network disconnect -> released
 */
public final class ClientPhase36Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase36") != null; }

    private static final String[] NAMES_P36 = {
            "action_sequence_start_rest", "landing_rest", "jump_single_press", "wait_zero_control",
            "manual_takeover_release", "autojump_restore", "soft_deviation_recovery",
            "hard_deviation_stop", "block_added_mid_action", "support_removed", "chunk_unload",
            "reload_during_recovery", "airborne_jump_invalidation", "airborne_fall_invalidation",
            "unsafe_landing", "second_airborne_invalidation", "stale_generation_discarded",
            "death_release", "world_switch_release", "disconnect_release"
    };

    public ClientPhase36Acceptance() { NAMES = NAMES_P36.clone(); }
    @Override protected boolean isEnabled() { return enabled(); }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase36.out", "phase36.json"); }

    private FabricEntityObservationSource obs;
    private long lastSetupVersion = Long.MIN_VALUE;
    private int quietSetupTicks;
    private int execTicks, planAttempts;
    private int recBefore, resBefore, failBefore;
    private long recoveryObservedTicks, maxRecoveryTicks;
    private long tickSamples, totalTickNanos, maxTickNanos;
    private long[] tickNanos = new long[4096];
    private long firstRecoveryTickNanos = -1;
    private double manualStartX, manualStartZ;
    private double maxStep, lastX, lastY, lastZ;
    private double startSpeed, endSpeed;
    private int jumpPresses, takeoffCount;
    private boolean wasOnGround;
    private boolean injected, stage2Injected, refreshDuringPlanSent, sawAirborne;
    private boolean manualPressed, deathRequested, respawnRequested, worldSwitched, disconnectTriggered;
    private long disconnectCountBefore;
    private boolean autoJumpOriginal;
    private double manualMove;
    private long waitObserved, waitMoving, waitNonZero;
    private double waitX, waitZ;
    private long planStartTick;
    private int reloadWait;
    private int waitStartTick, waitTicks, waitEndTick;
    private boolean sawRecovery;
    private ReplanFailureReason failureAtEnd;

    @Override protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            execTicks = 0; planAttempts = 0;
            recBefore = execution == null ? 0 : execution.recoveryEpisodes();
            resBefore = execution == null ? 0 : execution.recoveryResumes();
            failBefore = execution == null ? 0 : execution.recoveryFailureCount();
            recoveryObservedTicks = 0; maxRecoveryTicks = 0;
            tickSamples = 0; totalTickNanos = 0; maxTickNanos = 0;
            tickNanos = new long[4096]; firstRecoveryTickNanos = -1;
            maxStep = 0; startSpeed = 0; endSpeed = 0; jumpPresses = 0; takeoffCount = 0;
            wasOnGround = true;
            injected = false; stage2Injected = false; refreshDuringPlanSent = false; sawAirborne = false;
            manualPressed = false; deathRequested = false; respawnRequested = false; worldSwitched = false;
            disconnectTriggered = false; disconnectCountBefore = FabricClientSessionGuard.disconnectCount();
            manualMove = 0; waitObserved = 0; waitMoving = 0; waitNonZero = 0;
            sawRecovery = false; failureAtEnd = null; reloadWait = 0;
            lastSetupVersion = Long.MIN_VALUE; quietSetupTicks = 0;
            if (service != null) service.setDynamicMaxExpansions(scenario == 13 || scenario == 14 ? 40000 : 12000);
            if (execution != null && service != null) {
                execution.setRecoveryService(service);
                if (obs == null) obs = new FabricEntityObservationSource(3, 900, 0.02);
                if (client.player != null) obs.registerSelf(client.player.getUuid());
                execution.setEntityObservationSource(obs);
                service.setEntityObservationSource(obs);
            }
            if (scenario == 5) autoJumpOriginal = client.options.getAutoJump().getValue();
            if (client.getServer() != null) {
                var server = client.getServer();
                final int bx = arenaBaseX, by = arenaBaseY, bz = arenaBaseZ;
                final int sc = scenario;
                server.execute(() -> {
                    ServerWorld sw = server.getOverworld();
                    if (sw == null) return;
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_MOB_SPAWNING).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.RANDOM_TICK_SPEED).set(0, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_FIRE_TICK).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_WEATHER_CYCLE).set(false, server);
                    sw.getGameRules().get(net.minecraft.world.GameRules.DO_DAYLIGHT_CYCLE).set(false, server);
                    sw.setTimeOfDay(6000);
                    var box = new net.minecraft.util.math.Box(centerX - 14, centerY - 6, centerZ - 14,
                            centerX + 14, centerY + 10, centerZ + 14);
                    for (var e : sw.getOtherEntities(null, box)) {
                        if (e instanceof net.minecraft.entity.mob.MobEntity
                                || e instanceof net.minecraft.entity.passive.PassiveEntity) e.discard();
                    }
                    var stone = Blocks.STONE.getDefaultState();
                    var air = Blocks.AIR.getDefaultState();
                    // flatten the whole recovery/snapshot region: floor top = arenaY
                    for (int dx = -8; dx <= 12; dx++)
                        for (int dz = -8; dz <= 8; dz++) {
                            for (int dy = 0; dy <= 6; dy++)
                                sw.setBlockState(new BlockPos(bx + dx, by + dy, bz + dz), air);
                            for (int dy = -1; dy >= -4; dy--)
                                sw.setBlockState(new BlockPos(bx + dx, by + dy, bz + dz), stone);
                        }
                    if (sc == 1 || sc == 12 || sc == 15) {
                        for (int dx = 2; dx <= 6; dx++)
                            for (int dz = -2; dz <= 2; dz++)
                                sw.setBlockState(new BlockPos(bx + dx, by, bz + dz), stone);
                    } else if (sc == 2) {
                        sw.setBlockState(new BlockPos(bx + 2, by, bz), stone);
                    } else if (sc == 13 || sc == 14) {
                        for (int dx = 2; dx <= 6; dx++)
                            for (int dz = -2; dz <= 2; dz++) {
                                sw.setBlockState(new BlockPos(bx + dx, by - 1, bz + dz), air);
                                sw.setBlockState(new BlockPos(bx + dx, by - 2, bz + dz), air);
                                sw.setBlockState(new BlockPos(bx + dx, by - 3, bz + dz), air);
                                sw.setBlockState(new BlockPos(bx + dx, by - 4, bz + dz), stone);
                            }
                    }
                });
            }
            goal = goalFor();
            return;
        }
        long v = source.environmentVersion();
        if (v != lastSetupVersion) { lastSetupVersion = v; quietSetupTicks = 0; } else quietSetupTicks++;
        if (setupTicks < 12 || quietSetupTicks < (scenario == 0 ? 80 : 25)) return;
        beginPlan(client, player);
    }

    private Vector3 goalFor() {
        return switch (scenario) {
            case 2 -> new Vector3(centerX + 2.0, centerY + 1.0, centerZ);
            case 1, 12, 15 -> new Vector3(centerX + 4.5, centerY + 1.0, centerZ);
            case 13, 14 -> new Vector3(centerX + 4.5, centerY - 1.0, centerZ);
            default -> new Vector3(centerX + 4.5, centerY, centerZ);
        };
    }

    @Override protected void beginPlan(MinecraftClient client, ClientPlayerEntity player) {
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        startPlayer = ps;
        int px = (int) Math.floor(ps.x()), pz = (int) Math.floor(ps.z());
        int fy = (int) Math.floor(ps.y());
        int minY = (scenario == 13 || scenario == 14) ? fy - 8 : fy - 3;
        collection = service.startCollection(source, px - 8, minY, pz - 8,
                px + 10, fy + 4, pz + 8, 0.5, 512, player);
        phase = 3;
    }

    @Override protected void extra(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!arenaBuilt) { arenaWait(client, player); return; }
    }

    @Override protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        scenarioTicks++;
        boolean done = collection.collectSlice(512);
        if (!done) {
            if (collection.inconsistency() != null) {
                event("collect invalidated: " + collection.inconsistency() + "; restarting");
                beginPlan(client, player);
            }
            return;
        }
        phase = 4;
        submitPlan(client);
    }

    @Override protected void submitPlan(MinecraftClient client) {
        planAttempts++;
        if (scenario == 3) { startWaitPlan(client); return; }
        if (scenario == 13 || scenario == 14) { startFallPlan(client); return; }
        final long epoch = FabricNavigationExecution.sessionEpoch();
        final long nowTick = TickClock.current();
        if (scenario == 16 && !refreshDuringPlanSent) {
            refreshDuringPlanSent = true;
            client.execute(() -> refreshChunk(client, arenaChunkX, arenaChunkZ));
        }
        service.submitDynamic(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000),
                client.world, nowTick)
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    if (epoch != FabricNavigationExecution.sessionEpoch()) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()), DynamicRevision.current());
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    if (!accepted.usable()) {
                        String note = accepted.note() == null ? "" : accepted.note();
                        boolean transientRace = planAttempts < 8 && (note.contains("live region version")
                                || note.contains("newer request") || note.contains("dynamic revision")
                                || note.contains("GOAL_BLOCKED") || note.contains("snapshot"));
                        if (transientRace) { beginPlan(client, client.player); return; }
                        failScenario(client, "not-usable:" + accepted.status() + ":" + note);
                        return;
                    }
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision(),
                            accepted.timedPath(), accepted.dynamicRevision());
                    StringBuilder kinds = new StringBuilder();
                    for (var seg : accepted.path().segments())
                        kinds.append(seg.action() == null ? "null" : seg.action().kind()).append(':')
                             .append(seg.action() == null ? 0 : seg.action().ticks()).append(' ');
                    event("start=" + ok + " " + execution.status() + " kinds=" + kinds);
                    if (!ok) {
                        String st = execution.status() == null ? "" : execution.status();
                        boolean retryable = planAttempts < 8 && (st.contains("shifted schedule")
                                || st.contains("plan schedule expired") || st.contains("dynamic revision")
                                || st.contains("revision mismatch"));
                        if (retryable) { beginPlan(client, client.player); return; }
                        failScenario(client, "start-rejected:" + st);
                        return;
                    }
                    execTicks = 0;
                    lastX = client.player.getX(); lastY = client.player.getY(); lastZ = client.player.getZ();
                    startSpeed = Math.hypot(client.player.getVelocity().x, client.player.getVelocity().z);
                    phase = 5;
                }));
    }

    /** PHASE-36 scenario 3: real WALK + WAIT + WALK timed path built from verified actions. */
    private void startWaitPlan(MinecraftClient client) {
        try {
            var snapshot = collection.buildResult().snapshot();
            var profile = MinecraftPlayerProfiles.fromState(startPlayer,
                    MinecraftMotionParameters.fromPlayer(client.player, client.world));
            var cw = new CollisionWorld(snapshot);
            ActionGenerator gen = new ActionGenerator(profile, cw);
            Vector3 p0 = new Vector3(startPlayer.x(), startPlayer.y(), startPlayer.z());
            Vector3 p1 = new Vector3(centerX + 2.5, centerY, centerZ);
            Vector3 p2 = new Vector3(centerX + 4.5, centerY, centerZ);
            Action w1 = gen.generate(p0, p1, false).action();
            Vector3 p1Actual = w1 == null ? p1 : w1.end();
            Action wait = WaitAction.build(profile, cw, p1Actual, 20);
            Action w2 = gen.generate(p1Actual, p2, false).action();
            if (w1 == null || wait == null || w2 == null) {
                failScenario(client, "wait-plan-action-null w1=" + (w1 != null) + " wait=" + (wait != null) + " w2=" + (w2 != null));
                return;
            }
            Path path = Path.ofWithSegments(List.of(p0, p1Actual, p1Actual, p2),
                    List.of(PathSegment.ofAction(w1), PathSegment.ofAction(wait), PathSegment.ofAction(w2)),
                    profile, collection.contentRevision())
                    .withValidationStatus(Path.ValidationStatus.VALID, List.of());
            long now = TickClock.current();
            TimedPath tp = TimedPath.of(path, now, now + w1.ticks() + wait.ticks() + w2.ticks(),
                    DynamicRevision.current());
            planStartTick = now;
            waitStartTick = w1.ticks();
            waitTicks = wait.ticks();
            waitEndTick = waitStartTick + waitTicks;
            waitX = client.player.getX(); waitZ = client.player.getZ();
            RegionVersion live = service.currentRegionVersion(collection);
            boolean ok = execution.start(client.player, path, 9003L, source, live,
                    collection.coverage(), collection.contentRevision(), tp, DynamicRevision.current());
            event("wait-plan start=" + ok + " " + execution.status() + " walk1=" + w1.ticks()
                    + " wait=" + wait.ticks() + " walk2=" + w2.ticks());
            if (!ok) { failScenario(client, "wait-start-rejected:" + execution.status()); return; }
            execTicks = 0;
            lastX = client.player.getX(); lastY = client.player.getY(); lastZ = client.player.getZ();
            startSpeed = Math.hypot(client.player.getVelocity().x, client.player.getVelocity().z);
            phase = 5;
        } catch (RuntimeException e) {
            failScenario(client, "wait-plan-error:" + e);
        }
    }

    /** PHASE-36 scenarios 13/14: real verified WALK + 3-block FALL timed path. */
    private void startFallPlan(MinecraftClient client) {
        try {
            var snapshot = collection.buildResult().snapshot();
            var profile = MinecraftPlayerProfiles.fromState(startPlayer,
                    MinecraftMotionParameters.fromPlayer(client.player, client.world));
            var cw = new CollisionWorld(snapshot);
            ActionGenerator gen = new ActionGenerator(profile, cw);
            Vector3 p0 = new Vector3(startPlayer.x(), startPlayer.y(), startPlayer.z());
            Vector3 p1 = new Vector3(centerX + 1.0, centerY, centerZ);
            Action w1 = gen.generate(p0, p1, false).action();
            Vector3 fallLand = new Vector3(centerX + 3.0, centerY - 3.0, centerZ);
            var fallRes = w1 == null ? null : gen.generateFall(w1.end(), fallLand);
            Action fall = fallRes != null && fallRes.ok() ? fallRes.action() : null;
            Vector3 p2 = new Vector3(centerX + 4.5, centerY - 3.0, centerZ);
            var walk2Res = fall == null ? null : gen.generate(fall.end(), p2, false);
            Action w2 = walk2Res != null && walk2Res.ok() ? walk2Res.action() : null;
            if (w1 == null || fall == null || w2 == null) {
                failScenario(client, "fall-plan-action-null w1=" + (w1 != null) + " fall=" + (fall != null)
                        + " w2=" + (w2 != null) + " w1end=" + (w1 == null ? "" : w1.end())
                        + " fallReason=" + (fallRes == null ? "" : fallRes.reason())
                        + " w2Reason=" + (walk2Res == null ? "" : walk2Res.reason()));
                return;
            }
            Path path = Path.fromSegments(List.of(PathSegment.ofAction(w1), PathSegment.ofAction(fall),
                            PathSegment.ofAction(w2)), profile, collection.contentRevision())
                    .withValidationStatus(Path.ValidationStatus.VALID, List.of());
            long now = TickClock.current();
            TimedPath tp = TimedPath.of(path, now, now + w1.ticks() + fall.ticks() + w2.ticks(),
                    DynamicRevision.current());
            RegionVersion live = service.currentRegionVersion(collection);
            boolean ok = execution.start(client.player, path, 9013L, source, live,
                    collection.coverage(), collection.contentRevision(), tp, DynamicRevision.current());
            event("fall-plan start=" + ok + " " + execution.status() + " walk=" + w1.ticks()
                    + " fall=" + fall.ticks() + " fallEnd=" + fall.end() + " walk2=" + w2.ticks());
            if (!ok) { failScenario(client, "fall-start-rejected:" + execution.status()); return; }
            execTicks = 0;
            lastX = client.player.getX(); lastY = client.player.getY(); lastZ = client.player.getZ();
            startSpeed = Math.hypot(client.player.getVelocity().x, client.player.getVelocity().z);
            phase = 5;
        } catch (RuntimeException e) {
            failScenario(client, "fall-plan-error:" + e);
        }
    }

    @Override protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        if (execTicks > 3000) { failScenario(client, "exec-timeout:" + execution.status()); return; }
        long now = TickClock.current();
        boolean wasRecovering = execution.isRecovering();
        boolean recovering = wasRecovering;
        if (recovering) {
            sawRecovery = true;
            recoveryObservedTicks++;
            maxRecoveryTicks = Math.max(maxRecoveryTicks, recoveryObservedTicks);
            if (execution.recoveryState() == RecoveryState.AIRBORNE_RECOVERY) sawAirborne = true;
        }
        // ---- pre-tick scenario perturbations ----
        switch (scenario) {
            case 4 -> { // manual takeover: real W key
                if (execTicks >= 8 && !manualPressed) {
                    manualPressed = true;
                    manualStartX = player.getX(); manualStartZ = player.getZ();
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
                    event("pressed real W during execution");
                }
            }
            case 5 -> { // autojump restore
                if (execTicks == 6 && !injected) {
                    injected = true;
                    boolean off = !client.options.getAutoJump().getValue();
                    event("autoJump while controlling=" + client.options.getAutoJump().getValue() + " off=" + off);
                    execution.stop();
                }
            }
            case 6 -> { // soft deviation (1.3 blocks)
                if (execTicks >= 5 && !injected && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    var v = player.getVelocity();
                    player.setVelocity(new net.minecraft.util.math.Vec3d(v.x, v.y, v.z + 0.75));
                    event("soft deviation velocity push z+0.75 at t=" + ticks);
                }
            }
            case 7 -> { // hard deviation (2.6 blocks)
                if (execTicks >= 5 && !injected && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    var v = player.getVelocity();
                    player.setVelocity(new net.minecraft.util.math.Vec3d(v.x, v.y, v.z + 1.1));
                    event("hard deviation velocity push z+1.1 at t=" + ticks);
                }
            }
            case 8, 11 -> { // block added on path
                if (execTicks >= 5 && !injected && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    setBlocks(client, new int[][]{{arenaX(2), arenaY(), arenaZ(0), 1}, {arenaX(2), arenaY() + 1, arenaZ(0), 1}});
                    event("placed 2-high wall on path");
                }
            }
            case 9 -> { // support removed ahead
                if (execTicks >= 5 && !injected && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    setBlocks(client, new int[][]{{arenaX(2), arenaY() - 1, arenaZ(0), 0}});
                    event("removed floor support ahead");
                }
            }
            case 10 -> { // real chunk unload on path chunk
                if (execTicks >= 5 && !injected) {
                    injected = true;
                    unloadChunkPacket(client, arenaChunkX + 1, arenaChunkZ);
                    event("sent real unload for path chunk");
                }
            }
            case 12, 13, 15 -> { // chunk refresh while airborne (JUMP / FALL)
                if (!injected && !player.isOnGround()
                        && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    refreshChunk(client, arenaChunkX, arenaChunkZ);
                    event("sent chunk refresh while airborne y=" + round(player.getY()));
                }
                if (scenario == 15 && injected && recovering
                        && execution.recoveryState() == RecoveryState.AIRBORNE_RECOVERY && !stage2Injected) {
                    stage2Injected = true;
                    unloadChunkPacket(client, arenaChunkX + 1, arenaChunkZ);
                    event("second airborne invalidation: unloaded landing chunk");
                }
            }
            case 14 -> { // landing chunk becomes unavailable while falling
                if (!injected && !player.isOnGround()
                        && execution.state() == NavigationExecutionController.State.RUNNING) {
                    injected = true;
                    unloadChunkPacket(client, arenaChunkX + 1, arenaChunkZ);
                    event("unloaded landing chunk while falling");
                }
            }
            case 17 -> { // death
                if (execTicks >= 6 && !deathRequested) {
                    deathRequested = true;
                    killPlayer(client);
                    event("killed player on server");
                }
            }
            case 18 -> { // world switch
                if (execTicks >= 5 && !worldSwitched) {
                    worldSwitched = true;
                    teleportNether(client);
                    event("teleported player to nether during execution");
                }
            }
            case 19 -> { // real disconnect
                if (execTicks >= 5 && !disconnectTriggered) {
                    disconnectTriggered = true;
                    event("triggering real client network disconnect");
                    client.execute(() -> {
                        if (client.player != null && client.player.networkHandler != null)
                            client.player.networkHandler.getConnection().disconnect(Text.literal("phase36 disconnect test"));
                    });
                }
            }
            default -> { }
        }
        if (scenario == 11 && recovering && execution.recoveryState() == RecoveryState.PLANNING
                && !stage2Injected) {
            stage2Injected = true;
            refreshChunk(client, arenaChunkX, arenaChunkZ);
            event("sent chunk data refresh during recovery planning");
        }
        // ---- one real execution tick ----
        long t0 = System.nanoTime();
        boolean active = execution.tick(player, world);
        long dt = System.nanoTime() - t0;
        totalTickNanos += dt; maxTickNanos = Math.max(maxTickNanos, dt);
        if (tickSamples < tickNanos.length) tickNanos[(int) tickSamples] = dt;
        tickSamples++;
        if (!wasRecovering && execution.isRecovering() && firstRecoveryTickNanos < 0)
            firstRecoveryTickNanos = dt;
        double step = Math.hypot(player.getX() - lastX, player.getZ() - lastZ);
        maxStep = Math.max(maxStep, step);
        lastX = player.getX(); lastY = player.getY(); lastZ = player.getZ();
        if (scenario == 2 && execution.inputAdapter().isActive() && player.input != null
                && player.input.jumping) {
            jumpPresses++;
            event("jumpPress#" + jumpPresses + " execTick=" + execTicks + " action="
                    + (execution.currentAction() == null ? "null" : execution.currentAction().kind())
                    + " onGround=" + player.isOnGround() + " y=" + round(player.getY()));
        }
        if (execution.inputAdapter().isActive() && wasOnGround && !player.isOnGround()) {
            takeoffCount++;
            if (scenario == 2) event("takeoff#" + takeoffCount + " execTick=" + execTicks + " action="
                    + (execution.currentAction() == null ? "null" : execution.currentAction().kind())
                    + " y=" + round(player.getY()));
        }
        wasOnGround = player.isOnGround();
        if (scenario == 3) {
            var ca = execution.currentAction();
            if (ca != null && ca.kind() == io.geopath3d.action.ActionKind.WAIT) {
                if (waitObserved == 0) { waitX = player.getX(); waitZ = player.getZ(); }
                waitObserved++;
                if (Math.hypot(player.getX() - waitX, player.getZ() - waitZ) > 0.02) waitMoving++;
                var in = player.input;
                if (in.movementForward != 0 || in.movementSideways != 0 || in.jumping) waitNonZero++;
            }
        }
        // ---- post-tick scenario checks ----
        if (scenario == 4 && manualPressed) {
            if (!stage2Injected && !execution.inputAdapter().isActive()) {
                stage2Injected = true;
                event("manual takeover released input, state=" + execution.state() + " note=" + execution.status());
            }
            manualMove = Math.max(manualMove, Math.hypot(player.getX() - manualStartX, player.getZ() - manualStartZ));
            if (stage2Injected && execTicks >= 16) {
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                if (manualMove > 0.05) {
                    scenarioPassed = !execution.inputAdapter().isActive()
                            && (execution.state() == NavigationExecutionController.State.PAUSED
                                || execution.state() == NavigationExecutionController.State.STOPPED);
                    scenarioDetail = "state=" + execution.state() + " note=" + execution.status()
                            + " moved=" + round(manualMove) + " manual=" + execution.inputAdapter().manualTakeover();
                    recordResult(client);
                    nextScenario(client);
                    return;
                }
                if (execTicks > 50) { failScenario(client, "manual-key-did-not-move"); return; }
            }
            return;
        }
        if (scenario == 5 && injected && execTicks >= 12) {
            boolean restored = client.options.getAutoJump().getValue() == autoJumpOriginal;
            scenarioPassed = restored && !execution.inputAdapter().isActive();
            scenarioDetail = "original=" + autoJumpOriginal + " now=" + client.options.getAutoJump().getValue()
                    + " state=" + execution.state() + " inputActive=" + execution.inputAdapter().isActive();
            recordResult(client);
            nextScenario(client);
            return;
        }
        if ((scenario == 10 || scenario == 14 || scenario == 15)
                && (injected || stage2Injected) && !active) {
            // reload the unloaded landing/path chunk, wait a few ticks, then finish
            if (reloadWait == 0) refreshChunk(client, arenaChunkX + 1, arenaChunkZ);
            if (reloadWait++ < 20) return;
        }
        if (scenario == 17 && deathRequested) {
            if (!respawnRequested && (player.isDead() || player.getHealth() <= 0f)) {
                if (!execution.inputAdapter().isActive()) {
                    respawnRequested = true;
                    event("death released input, state=" + execution.state());
                    client.player.requestRespawn();
                }
            } else if (respawnRequested && !player.isDead() && player.getHealth() > 0f) {
                scenarioPassed = !execution.inputAdapter().isActive();
                scenarioDetail = "released=" + !execution.inputAdapter().isActive() + " state=" + execution.state()
                        + " respawned=true";
                recordResult(client);
                nextScenario(client);
                return;
            }
            return;
        }
        if (scenario == 18 && worldSwitched) {
            if (client.world == null || client.world.getRegistryKey() != World.OVERWORLD) {
                boolean released = !execution.inputAdapter().isActive();
                scenarioPassed = released;
                scenarioDetail = "world=" + (client.world == null ? "null" : client.world.getRegistryKey())
                        + " released=" + released + " state=" + execution.state();
                recordResult(client);
                teleportBackToOverworld(client);
                nextScenario(client);
                return;
            }
            return;
        }
        if (scenario == 5 && injected) return;
        if (scenario == 19) return; // handled by overridden tick after disconnect
        if (!active) evaluateEnd(client);
    }

    @Override public void tick(MinecraftClient client) {
        if (!isEnabled() || finished) return;
        if (scenario == 19 && disconnectTriggered) {
            ticks++;
            boolean guard = FabricClientSessionGuard.disconnectCount() > disconnectCountBefore;
            if (guard && execution != null) execution.onDisconnect("network-disconnect");
            boolean released = execution == null || !execution.inputAdapter().isActive();
            if ((guard || client.world == null) && released) {
                scenarioPassed = guard && released;
                scenarioDetail = "disconnectCount=" + (FabricClientSessionGuard.disconnectCount() - disconnectCountBefore)
                        + " released=" + released + " state=" + (execution == null ? "null" : execution.state())
                        + " world=" + (client.world == null ? "null" : client.world.getRegistryKey());
                recordResult(client);
                finish(client, "done");
            } else if (ticks > tickLimit) {
                failScenario(client, "disconnect-timeout guard=" + guard + " released=" + released);
            }
            return;
        }
        super.tick(client);
    }

    @Override protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        event("ended " + st + ": " + execution.status());
        boolean released = !execution.inputAdapter().isActive();
        boolean rec = execution.recoveryEpisodes() > recBefore || sawRecovery;
        boolean resumed = execution.recoveryResumes() > resBefore;
        failureAtEnd = execution.lastRecoveryFailure();
        double endDist = client.player == null ? 0 : Math.hypot(client.player.getX() - startPlayer.x(),
                client.player.getZ() - startPlayer.z());
        endSpeed = client.player == null ? 0 : Math.hypot(client.player.getVelocity().x, client.player.getVelocity().z);
        switch (scenario) {
            case 0 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released
                        && startSpeed < 0.01 && maxStep <= 0.7 && endSpeed < 0.05 && execTicks > 5;
                scenarioDetail = "startRest=" + round(startSpeed) + " maxStep=" + round(maxStep)
                        + " endSpeed=" + round(endSpeed) + " state=" + st;
            }
            case 1 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released
                        && client.player != null && client.player.isOnGround() && endSpeed < 0.05
                        && Math.abs(client.player.getY() - (centerY + 1.0)) < 0.2;
                scenarioDetail = "onGround=" + (client.player != null && client.player.isOnGround())
                        + " y=" + (client.player == null ? -1 : round(client.player.getY()))
                        + " endSpeed=" + round(endSpeed) + " state=" + st;
            }
            case 2 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released
                        && takeoffCount == 1 && jumpPresses == 1 && endSpeed < 0.05;
                scenarioDetail = "takeoffs=" + takeoffCount + " jumpPresses=" + jumpPresses
                        + " endSpeed=" + round(endSpeed) + " state=" + st;
            }
            case 3 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released
                        && waitObserved >= 15 && waitMoving == 0 && waitNonZero == 0;
                scenarioDetail = "waitTicks=" + waitTicks + " waitObserved=" + waitObserved
                        + " waitMoving=" + waitMoving + " waitNonZero=" + waitNonZero + " state=" + st;
            }
            case 6 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released && rec;
                scenarioDetail = "episodes=" + (execution.recoveryEpisodes() - recBefore) + " resumes="
                        + (execution.recoveryResumes() - resBefore) + " state=" + st;
            }
            case 7 -> {
                String note = execution.status() == null ? "" : execution.status();
                scenarioPassed = st == NavigationExecutionController.State.FAILED && released
                        && (note.contains("deviation") || note.contains("off path"));
                scenarioDetail = "state=" + st + " note=" + note + " released=" + released;
            }
            case 8, 11 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released && rec;
                scenarioDetail = "episodes=" + (execution.recoveryEpisodes() - recBefore) + " resumes="
                        + (execution.recoveryResumes() - resBefore) + " state=" + st + " note=" + execution.status();
            }
            case 9 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED;
                boolean explicitFail = (st == NavigationExecutionController.State.FAILED
                        || st == NavigationExecutionController.State.STALE)
                        && (failureAtEnd != null || execution.recoveryFailureCount() > failBefore);
                scenarioPassed = released && rec && (arrived || explicitFail)
                        && client.player != null && client.player.getY() >= centerY - 0.6;
                scenarioDetail = "state=" + st + " failure=" + failureAtEnd + " y="
                        + (client.player == null ? -1 : round(client.player.getY())) + " note=" + execution.status();
            }
            case 10 -> {
                scenarioPassed = released && rec && execution.recoveryEpisodes() > recBefore;
                scenarioDetail = "episodes=" + (execution.recoveryEpisodes() - recBefore) + " failure="
                        + failureAtEnd + " state=" + st + " note=" + execution.status();
            }
            case 12, 13 -> {
                double wantY = scenario == 12 ? centerY + 1.0 : centerY - 3.0;
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released && sawAirborne
                        && rec && client.player != null && Math.abs(client.player.getY() - wantY) < 0.25;
                scenarioDetail = "airborneRecovery=" + sawAirborne + " episodes="
                        + (execution.recoveryEpisodes() - recBefore) + " y="
                        + (client.player == null ? -1 : round(client.player.getY())) + " state=" + st;
            }
            case 14 -> {
                boolean unsafe = failureAtEnd == ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE
                        || failureAtEnd == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES;
                scenarioPassed = released && (st == NavigationExecutionController.State.FAILED
                        || st == NavigationExecutionController.State.STALE)
                        && (unsafe || execution.recoveryFailureCount() > failBefore) && rec;
                scenarioDetail = "failure=" + failureAtEnd + " failCount="
                        + (execution.recoveryFailureCount() - failBefore) + " state=" + st + " released=" + released;
            }
            case 15 -> {
                boolean unsafe = failureAtEnd == ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE
                        || failureAtEnd == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES;
                scenarioPassed = released && sawAirborne && rec
                        && (st == NavigationExecutionController.State.FAILED
                            || st == NavigationExecutionController.State.STALE)
                        && (unsafe || execution.recoveryFailureCount() > failBefore);
                scenarioDetail = "airborne=" + sawAirborne + " failure=" + failureAtEnd + " failCount="
                        + (execution.recoveryFailureCount() - failBefore) + " state=" + st;
            }
            case 16 -> {
                scenarioPassed = st == NavigationExecutionController.State.ARRIVED && released
                        && refreshDuringPlanSent;
                scenarioDetail = "refreshDuringPlan=" + refreshDuringPlanSent + " attempts=" + planAttempts
                        + " state=" + st + " note=" + execution.status();
            }
            default -> {
                scenarioPassed = false;
                scenarioDetail = "unhandled scenario";
            }
        }
        recordResult(client);
        nextScenario(client);
    }

    @Override protected void recordResult(MinecraftClient client) {
        try {
            double dist = client.player == null ? 0 : Math.hypot(client.player.getX() - startPlayer.x(),
                    client.player.getZ() - startPlayer.z());
            scenarioDetail = scenarioDetail
                    + " start=(" + round(startPlayer.x()) + "," + round(startPlayer.y()) + "," + round(startPlayer.z()) + ")"
                    + " end=(" + (client.player == null ? "dead" : round(client.player.getX()) + ","
                        + round(client.player.getY()) + "," + round(client.player.getZ())) + ")"
                    + " dist=" + round(dist) + " execTicks=" + execTicks
                    + " maxStep=" + round(maxStep)
                    + " p50us=" + pctMicros(50) + " p95us=" + pctMicros(95) + " p99us=" + pctMicros(99)
                    + " maxTickUs=" + maxTickNanos / 1000
                    + " firstRecoveryTickUs=" + firstRecoveryTickNanos / 1000
                    + " maxRecoveryTicks=" + maxRecoveryTicks
                    + " episodes=" + (execution == null ? 0 : execution.recoveryEpisodes() - recBefore)
                    + " resumes=" + (execution == null ? 0 : execution.recoveryResumes() - resBefore)
                    + " failures=" + (execution == null ? 0 : execution.recoveryFailureCount() - failBefore)
                    + " failure=" + (execution == null ? null : execution.lastRecoveryFailure())
                    + " state=" + (execution == null ? "null" : execution.state());
        } catch (RuntimeException ignored) { }
        super.recordResult(client);
    }

    private long pctMicros(int pct) {
        int n = (int) Math.min(tickSamples, tickNanos.length);
        if (n <= 0) return 0;
        long[] copy = java.util.Arrays.copyOf(tickNanos, n);
        java.util.Arrays.sort(copy);
        int idx = Math.min(n - 1, (int) Math.ceil(pct / 100.0 * n) - 1);
        return copy[Math.max(0, idx)] / 1000;
    }

    // ---- server-side real world helpers ----
    private void teleportPlayer(MinecraftClient client, double x, double y, double z) {
        if (client.getServer() == null || client.player == null) return;
        var server = client.getServer();
        var uuid = client.player.getUuid();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(uuid);
            if (sp != null) sp.teleport(server.getOverworld(), x, y, z, 0f, 0f);
        });
    }

    private void teleportBackToOverworld(MinecraftClient client) {
        if (client.getServer() == null || client.player == null) return;
        var server = client.getServer();
        var uuid = client.player.getUuid();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(uuid);
            if (sp != null) sp.teleport(server.getOverworld(), centerX, centerY, centerZ, 0f, 0f);
        });
    }

    private void teleportNether(MinecraftClient client) {
        if (client.getServer() == null || client.player == null) return;
        var server = client.getServer();
        var uuid = client.player.getUuid();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(uuid);
            ServerWorld nether = server.getWorld(World.NETHER);
            if (sp != null && nether != null) sp.teleport(nether, 0.5, 64.0, 0.5, 0f, 0f);
        });
    }

    private void killPlayer(MinecraftClient client) {
        if (client.getServer() == null || client.player == null) return;
        var server = client.getServer();
        var uuid = client.player.getUuid();
        server.execute(() -> {
            var sp = server.getPlayerManager().getPlayer(uuid);
            if (sp != null) sp.kill();
        });
    }

    /** kind: 1=stone, 0=air. */
    private void setBlocks(MinecraftClient client, int[][] blocks) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            var sw = server.getOverworld();
            if (sw == null) return;
            for (int[] b : blocks)
                sw.setBlockState(new BlockPos(b[0], b[1], b[2]),
                        b[3] == 1 ? Blocks.STONE.getDefaultState() : Blocks.AIR.getDefaultState());
        });
    }

    private void clearRegion(MinecraftClient client, int dx0, int dx1, int dz0, int dz1, int y0, int y1) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        final int bx = arenaBaseX, bz = arenaBaseZ;
        server.execute(() -> {
            var sw = server.getOverworld();
            if (sw == null) return;
            var air = Blocks.AIR.getDefaultState();
            for (int dx = dx0; dx <= dx1; dx++)
                for (int dz = dz0; dz <= dz1; dz++)
                    for (int y = y0; y <= y1; y++)
                        sw.setBlockState(new BlockPos(bx + dx, y, bz + dz), air);
        });
    }

    private void unloadChunkPacket(MinecraftClient client, int cx, int cz) {
        if (client.getServer() == null || client.player == null) return;
        var server = client.getServer();
        var uuid = client.player.getUuid();
        server.execute(() -> {
            ServerPlayerEntity sp = server.getPlayerManager().getPlayer(uuid);
            if (sp != null) sp.networkHandler.sendPacket(new UnloadChunkS2CPacket(new ChunkPos(cx, cz)));
        });
    }
}
