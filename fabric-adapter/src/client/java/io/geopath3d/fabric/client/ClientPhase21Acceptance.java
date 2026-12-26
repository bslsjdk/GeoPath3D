package io.geopath3d.fabric.client;

import io.geopath3d.action.ActionKind;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import net.minecraft.block.Block;
import net.minecraft.block.Blocks;
import net.minecraft.block.BlockState;
import net.minecraft.block.SlabBlock;
import net.minecraft.block.enums.SlabType;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.registry.Registries;
import net.minecraft.server.network.ServerPlayerEntity;
import net.minecraft.server.world.ServerWorld;
import net.minecraft.util.Identifier;
import net.minecraft.util.math.BlockPos;
import net.minecraft.world.World;

import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;

/**
 * PHASE-21 real-client acceptance scenarios (-Dgeopath3d.phase21=1).
 *
 * Runs inside the real Minecraft 1.21.1 Fabric client. Each scenario builds a real block
 * structure with the integrated server, lets the normal snapshot collector read the client
 * world, plans with the action model (motion parameters read from the live player), and lets
 * the controller drive the real player through the vanilla input/physics path. Nothing here
 * teleports the player during execution; only the setup of the descending scenario places the
 * player on the top platform before planning, exactly like a player who walked up there.
 */
public final class ClientPhase21Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase21") != null; }

    public ClientPhase21Acceptance() {
        NAMES = new String[]{
                "flat_walk", "slab_step_up", "stairs_up", "stairs_down", "jump_one_block",
                "jump_ceiling_blocked", "pillar_too_high_unreachable", "manual_takeover_in_flight",
                "refresh_during_jump", "no_teleport_walk", "autojump_disabled_restored",
                "jump_single_press", "arrive_releases_input"
        };
    }

    @Override protected boolean isEnabled() { return enabled(); }

    @Override protected String outPath() {
        return System.getProperty("geopath3d.phase21.out", "phase21.json");
    }

    private Path plannedPath;
    private final TreeSet<String> plannedKinds = new TreeSet<>();
    private int jumpPressTicks;
    private int takeoffCount;
    private boolean wasOnGround = true;
    private boolean takeoffSeen;
    private boolean landingSeen;
    private boolean manualInjected;
    private boolean autoJumpBefore, autoJumpDuring;
    private double maxStepPerTick;
    private double lastX, lastY, lastZ;
    private double maxYSeen;
    private boolean keyPressedAfterArrival;
    private int keyTicksAfterArrival;
    private boolean teleportPlanned;
    private int envQuietTicks;
    private long envLast = -1;
    private boolean expectNoPath;
    private boolean noPathSeen;

    private int planAttempts;
    private boolean structureBuilt;

    @Override
    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            plannedPath = null;
            plannedKinds.clear();
            jumpPressTicks = 0; takeoffCount = 0; takeoffSeen = false; landingSeen = false;
            manualInjected = false; autoJumpBefore = false; autoJumpDuring = false;
            maxStepPerTick = 0; maxYSeen = player.getY();
            keyPressedAfterArrival = false; keyTicksAfterArrival = 0;
            teleportPlanned = false; envQuietTicks = 0; envLast = -1;
            expectNoPath = false; noPathSeen = false; planAttempts = 0; structureBuilt = false;
            wasOnGround = player.isOnGround();
            buildStructure(client, player);
            goal = goalFor();
            if (scenario == 5 || scenario == 6) expectNoPath = true;
            if (scenario == 10 || scenario == 11) {
                // the user's setting before auto control: forced on so the disable/restore path is exercised
                client.options.getAutoJump().setValue(true);
                autoJumpBefore = true;
            }
            return;
        }
        long v = source.environmentVersion();
        if (v != envLast) { envLast = v; envQuietTicks = 0; }
        else envQuietTicks++;
        // wait until the world version has been quiet long enough that a chunk load from the
        // arena teleport cannot race the snapshot collection (that would stale the plan gate)
        if (setupTicks < 12 || envQuietTicks < 25) return;
        if (scenario == 3 && !teleportPlanned) {
            // place the player on the top platform (setup only, before planning)
            if (client.getServer() != null) {
                var server = client.getServer();
                var sp = server.getPlayerManager().getPlayer(player.getUuid());
                double tx = centerX + 2.5, ty = arenaY() + 3.0, tz = centerZ;
                if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(), tx, ty, tz, 0f, 0f));
            }
            teleportPlanned = true;
            // do NOT reset setupTicks: setupTicks == 1 is the one-time structure-build entry;
            // resetting it would rebuild the arena and re-enter the teleport branch forever.
            return;
        }
        if (scenario == 3) {
            boolean atTop = Math.abs(player.getY() - (arenaY() + 3.0)) < 0.2
                    && player.isOnGround() && player.getVelocity().horizontalLengthSquared() < 0.001;
            if (!atTop && setupTicks < 120) return;
            if (!atTop) { failScenario(client, "could not stand on top platform"); return; }
        }
        structureBuilt = true;
        beginPlan(client, player);
    }

    private void buildStructure(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 1 -> placeSlab(client, arenaX(2), arenaY(), arenaZ(0), false);
            case 2 -> {
                // ascending steps: 0.5, 1.0, 1.5
                placeSlab(client, arenaX(2), arenaY(), arenaZ(0), false);
                placeSlab(client, arenaX(3), arenaY(), arenaZ(0), true);
                placeSlab(client, arenaX(4), arenaY() + 1, arenaZ(0), false);
            }
            case 3 -> {
                // 3-high platform at dx 2..3 (player teleports on top), then descending steps
                for (int dx = 2; dx <= 3; dx++)
                    for (int dz = -1; dz <= 1; dz++)
                        for (int dy = 0; dy <= 2; dy++)
                            placeBlock(client, arenaX(dx), arenaY() + dy, arenaZ(dz), "stone");
                placeSlab(client, arenaX(4), arenaY() + 2, arenaZ(0), false); // top 2.5
                placeSlab(client, arenaX(5), arenaY() + 1, arenaZ(0), true);  // top 2.0
                placeSlab(client, arenaX(6), arenaY() + 1, arenaZ(0), false); // top 1.5
            }
            case 4, 7, 8, 11, 12 -> placeBlock(client, arenaX(2), arenaY(), arenaZ(0), "stone");
            case 5 -> {
                placeBlock(client, arenaX(2), arenaY(), arenaZ(0), "stone");
                // ceiling two blocks above the floor over the platform: a standing player fits on
                // the floor, but the body on top of the 1-block platform (head at +2.8) does not
                // fit under the ceiling, and a jump apex would hit it too. No plan may claim a
                // jump onto that platform.
                for (int dx = 1; dx <= 3; dx++)
                    for (int dz = -1; dz <= 1; dz++)
                        placeBlock(client, arenaX(dx), arenaY() + 2, arenaZ(dz), "stone");
            }
            case 6 -> {
                // 3-high pillar: a vanilla jump reaches 1.2522, so the top is unreachable
                for (int dy = 0; dy <= 2; dy++)
                    placeBlock(client, arenaX(2), arenaY() + dy, arenaZ(0), "stone");
            }
            default -> { }
        }
    }

    private Vector3 goalFor() {
        return switch (scenario) {
            case 0, 9, 10, 13 -> new Vector3(centerX + 4, centerY, centerZ);
            case 1 -> new Vector3(centerX + 2, centerY + 0.5, centerZ);
            case 2 -> new Vector3(centerX + 4, centerY + 1.5, centerZ);
            case 3 -> new Vector3(centerX + 6, centerY + 1.5, centerZ);
            case 4, 7, 8, 11, 12 -> new Vector3(centerX + 2, centerY + 1.0, centerZ);
            case 5 -> new Vector3(centerX + 2, centerY + 1.0, centerZ);
            case 6 -> new Vector3(centerX + 2, centerY + 3.0, centerZ);
            default -> new Vector3(centerX + 4, centerY, centerZ);
        };
    }

    private void placeSlab(MinecraftClient client, int x, int y, int z, boolean top) {
        BlockState state = Blocks.STONE_SLAB.getDefaultState().with(SlabBlock.TYPE, top ? SlabType.TOP : SlabType.BOTTOM);
        placeState(client, x, y, z, state);
    }

    private void placeState(MinecraftClient client, int x, int y, int z, BlockState state) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        BlockPos pos = new BlockPos(x, y, z);
        placed.add(pos);
        server.execute(() -> {
            var w = server.getOverworld();
            if (w != null) w.setBlockState(pos, state);
        });
    }

    private void placeAir(MinecraftClient client, int x, int y, int z) {
        placeState(client, x, y, z, Blocks.AIR.getDefaultState());
    }

    @Override
    protected void collect(MinecraftClient client, ClientPlayerEntity player) {
        long before = collection.scannedBlocks();
        boolean done = collection.collectSlice(512);
        if (!done) {
            if (collection.inconsistency() != null) beginPlan(client, player);
            return;
        }
        phase = 4;
        submitPlan(client);
    }

    /** PHASE-34: transient planning race (not a real NO_PATH / blocked verdict). */
    private static boolean isTransientRace(io.geopath3d.fabric.FabricNavigationService.Result accepted) {
        if (accepted == null || accepted.usable()) return false;
        if (accepted.status() == io.geopath3d.runtime.NavigationCoordinator.Status.STALE) return true;
        String note = accepted.note() == null ? "" : accepted.note();
        return note.contains("live region version") || note.contains("newer request")
                || note.contains("player moved during planning");
    }

    @Override
    protected void submitPlan(MinecraftClient client) {
        planAttempts++;
        service.submit(collection, startPlayer, goal, 0.5,
                SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                .thenAccept(res -> client.execute(() -> {
                    if (finished || client.world == null || client.player == null) return;
                    PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                    RegionVersion live = service.currentRegionVersion(collection);
                    var accepted = service.acceptResult(res, client.world, now, live,
                            String.valueOf(client.world.getRegistryKey()));
                    event("plan -> " + accepted.status() + " (" + accepted.note() + ")");
                    if (expectNoPath) {
                        // PHASE-34: a transient STALE (live region version changed during
                        // planning) is NOT proof that the goal has no path: retry the same goal
                        // first, and only a genuine planner REJECTION counts as noPathSeen.
                        // The baseline run passed pillar_too_high_unreachable on a STALE result.
                        if (isTransientRace(accepted) && planAttempts < 4) {
                            event("transient plan race, retrying same goal: " + accepted.note());
                            beginPlan(client, client.player);
                            return;
                        }
                        boolean rejected = accepted.status()
                                == io.geopath3d.runtime.NavigationCoordinator.Status.REJECTED
                                && accepted.path() == null;
                        noPathSeen = rejected;
                        scenarioPassed = rejected;
                        scenarioDetail = "status=" + accepted.status() + " note=" + accepted.note()
                                + " noPath=" + rejected;
                        recordResult(client);
                        nextScenario(client);
                        return;
                    }
                    if (!accepted.usable()) {
                        // PHASE-34: a live-region-version race (STALE) is transient: re-collect
                        // and retry the SAME goal. Every Phase21 scenario has a fixed geometry
                        // and goal (goalFor()); falling back to another candidate silently
                        // bypassed the stairs/wall geometry (stairs_up walked to +z instead).
                        if (isTransientRace(accepted) && planAttempts < 4) {
                            event("transient plan race, retrying same goal: " + accepted.note());
                            beginPlan(client, client.player);
                            return;
                        }
                        failScenario(client, "not-usable:" + accepted.status() + ":" + accepted.note());
                        return;
                    }
                    plannedPath = accepted.path();
                    plannedKinds.clear();
                    for (PathSegment seg : plannedPath.segments()) {
                        if (seg.hasAction()) plannedKinds.add(seg.action().kind().name());
                    }
                    event("planned kinds=" + plannedKinds + " segments=" + plannedPath.segments().size()
                            + " goal=" + fmt(plannedPath.goal().x(), plannedPath.goal().y(), plannedPath.goal().z()));
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + ok + " " + execution.status());
                    if (!ok) { failScenario(client, "start-rejected"); return; }
                    execTicks = 0;
                    lastX = client.player.getX(); lastY = client.player.getY(); lastZ = client.player.getZ();
                    phase = 5;
                }));
    }

    @Override
    protected void executing(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        execTicks++;
        if (execTicks > 2400) { failScenario(client, "exec-timeout"); return; }
        switch (scenario) {
            case 7 -> {
                if (!manualInjected && execution.ticks() >= 4) {
                    manualInjected = true;
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_SPACE, 0), true);
                    event("pressed real jump key during action at tick " + execution.ticks());
                }
            }
            case 8 -> {
                if (stage == 0 && execution.ticks() >= 2 && !player.isOnGround()) {
                    refreshChunk(client, arenaChunkX, arenaChunkZ);
                    stage = 1;
                    event("sent chunk refresh during flight at tick " + execution.ticks());
                }
            }
            default -> { }
        }
        if (scenario == 12 && stage == 1) {
            keyTicksAfterArrival++;
            if (keyTicksAfterArrival <= 8) maxStepPerTick = Math.max(maxStepPerTick,
                    Math.hypot(player.getX() - lastX, player.getZ() - lastZ));
            if (keyTicksAfterArrival == 8) {
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), false);
                stage = 2;
                event("released W after arrival, moved=" + round(maxStepPerTick));
            }
            if (stage == 2) evaluateEnd(client);
            return;
        }
        boolean active = execution.tick(player, world);
        // observe the real input state after this tick's vanilla movement
        if (player.input != null && player.input.jumping) jumpPressTicks++;
        boolean onGround = player.isOnGround();
        if (wasOnGround && !onGround) takeoffCount++;
        if (!wasOnGround && onGround) landingSeen = true;
        wasOnGround = onGround;
        double step = Math.hypot(player.getX() - lastX, player.getZ() - lastZ);
        if (step > maxStepPerTick && step < 4.0) maxStepPerTick = step;
        lastX = player.getX(); lastY = player.getY(); lastZ = player.getZ();
        maxYSeen = Math.max(maxYSeen, player.getY());
        if (scenario == 10 && execution.isActive() && player.input != null) {
            autoJumpDuring = Boolean.TRUE.equals(client.options.getAutoJump().getValue());
        }
        if (!active) evaluateEnd(client);
    }

    @Override
    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        event("ended " + st + ": " + execution.status());
        boolean released = !execution.inputAdapter().isActive();
        switch (scenario) {
            case 0, 9, 10 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                if (scenario == 0) {
                    scenarioPassed = arrived && plannedKinds.contains("WALK");
                    scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " note=" + execution.status();
                } else if (scenario == 9) {
                    scenarioPassed = arrived && maxStepPerTick > 0.05 && maxStepPerTick < 0.5;
                    scenarioDetail = "state=" + st + " maxStepPerTick=" + round(maxStepPerTick)
                            + " note=" + execution.status();
                } else {
                    boolean restored = Boolean.valueOf(autoJumpBefore).equals(client.options.getAutoJump().getValue());
                    scenarioPassed = arrived && !autoJumpDuring && restored;
                    scenarioDetail = "state=" + st + " before=" + autoJumpBefore + " during=" + autoJumpDuring
                            + " after=" + client.options.getAutoJump().getValue() + " restored=" + restored;
                }
            }
            case 1, 2, 3 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                String expectKind = scenario == 3 ? "STEP_DOWN" : "STEP_UP";
                scenarioPassed = arrived && plannedKinds.contains(expectKind) && jumpPressTicks == 0;
                scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " jumpPressTicks=" + jumpPressTicks
                        + " end=" + fmt(client.player.getX(), client.player.getY(), client.player.getZ())
                        + " note=" + execution.status();
            }
            case 4 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                boolean jumped = plannedKinds.contains("JUMP");
                scenarioPassed = arrived && jumped && takeoffCount >= 1 && landingSeen && jumpPressTicks == 1;
                scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " takeoffs=" + takeoffCount
                        + " landing=" + landingSeen + " jumpPressTicks=" + jumpPressTicks
                        + " maxY=" + round(maxYSeen) + " note=" + execution.status();
            }
            case 11 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                boolean restored = Boolean.valueOf(autoJumpBefore).equals(client.options.getAutoJump().getValue());
                scenarioPassed = arrived && plannedKinds.contains("JUMP") && !autoJumpDuring
                        && restored && takeoffCount >= 1 && jumpPressTicks == 1;
                scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " before=" + autoJumpBefore
                        + " during=" + autoJumpDuring + " after=" + client.options.getAutoJump().getValue()
                        + " restored=" + restored + " takeoffs=" + takeoffCount
                        + " jumpPressTicks=" + jumpPressTicks + " note=" + execution.status();
            }
            case 5, 6 -> {
                scenarioPassed = noPathSeen;
                scenarioDetail = "noPath=" + noPathSeen + " state=" + st + " note=" + execution.status();
            }
            case 7 -> {
                boolean stopped = st == NavigationExecutionController.State.STOPPED && released;
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_SPACE, 0), false);
                scenarioPassed = stopped && manualInjected;
                scenarioDetail = "state=" + st + " released=" + released + " note=" + execution.status();
            }
            case 8 -> {
                boolean stale = st == NavigationExecutionController.State.STALE && released;
                scenarioPassed = stale && stage == 1;
                scenarioDetail = "state=" + st + " released=" + released + " note=" + execution.status();
            }
            case 12 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                if (arrived && stage == 0) {
                    stage = 1; keyTicksAfterArrival = 0; maxStepPerTick = 0;
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_W, 0), true);
                    event("pressed W after arrival");
                    return;
                }
                scenarioPassed = arrived && maxStepPerTick > 0.1;
                scenarioDetail = "state=" + st + " movedAfterRelease=" + round(maxStepPerTick)
                        + " note=" + execution.status();
            }
            default -> {
                scenarioPassed = false;
                scenarioDetail = "unhandled scenario";
            }
        }
        recordResult(client);
        nextScenario(client);
    }

    @Override
    protected void extra(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!arenaBuilt) { arenaWait(client, player); return; }
    }
}
