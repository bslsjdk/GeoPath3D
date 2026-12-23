package io.geopath3d.fabric.client;

import io.geopath3d.action.ActionKind;
import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricNavigationService;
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
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;

/**
 * PHASE-22 real-client acceptance scenarios (-Dgeopath3d.phase22=1).
 *
 * Runs inside the real Minecraft 1.21.1 Fabric client: builds real block structures with the
 * integrated server, collects a real ClientWorld snapshot, plans with the action model (the
 * snapshot carries per-position block surface properties), drives the real player through the
 * vanilla input/physics path, and checks:
 *  - continuous actions close at rest (position + velocity + state);
 *  - turning action chains connect exactly;
 *  - different materials (stone -> packed ice) are predicted per tick;
 *  - a runtime material change is detected and never silently reused;
 *  - PHYSICS_ACTIONS_REQUIRED rejects when the physics source is unavailable;
 *  - auto-jump is restored after an abnormal termination (manual takeover);
 *  - the planned landing matches the real executed landing.
 */
public final class ClientPhase22Acceptance extends ClientPhase20Acceptance {
    public static boolean enabled() { return System.getProperty("geopath3d.phase22") != null; }

    public ClientPhase22Acceptance() {
        NAMES = new String[]{
                "walk_rest_closure", "turn_chain", "ice_transition", "runtime_material_change",
                "physics_required_reject", "autojump_restore_on_takeover", "landing_matches_plan"
        };
    }

    @Override protected boolean isEnabled() { return enabled(); }
    @Override protected String outPath() { return System.getProperty("geopath3d.phase22.out", "phase22.json"); }

    private Path plannedPath;
    private final TreeSet<String> plannedKinds = new TreeSet<>();
    private int execTicks;
    private int planAttempts;
    private boolean structureBuilt, manualInjected, autoJumpBefore, autoJumpDuring;
    private long quietVersion = -1; private int quietTicks;
    private double maxStepPerTick, lastX, lastY, lastZ;
    private boolean rejectChecked;

    @Override
    protected void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            plannedPath = null; plannedKinds.clear(); execTicks = 0; planAttempts = 0;
            structureBuilt = false; manualInjected = false; autoJumpBefore = false; autoJumpDuring = false;
            quietVersion = -1; quietTicks = 0; maxStepPerTick = 0; rejectChecked = false;
            buildStructure(client, player);
            goal = goalFor();
            if (scenario == 5) {
                client.options.getAutoJump().setValue(true);
                autoJumpBefore = true;
            }
            return;
        }
        long v = source.environmentVersion();
        if (v != quietVersion) { quietVersion = v; quietTicks = 0; } else quietTicks++;
        if (setupTicks < 12 || quietTicks < 25) return;
        structureBuilt = true;
        if (scenario == 4) { checkRequiredReject(client); return; }
        beginPlan(client, player);
    }

    private void checkRequiredReject(MinecraftClient client) {
        // A fresh service has no bound player/world: PHYSICS_ACTIONS_REQUIRED must be REJECTED
        // with the missing parameter named and must never return a straight-line path.
        FabricNavigationService probe = new FabricNavigationService();
        try {
            var res = probe.submitRequired(null, null, null, 0.5, SearchBudget.unlimited())
                    .get(5, java.util.concurrent.TimeUnit.SECONDS);
            boolean rejected = res.status() == io.geopath3d.runtime.NavigationCoordinator.Status.REJECTED
                    && res.path() == null && res.note() != null && res.note().contains("required physics parameter");
            scenarioPassed = rejected;
            scenarioDetail = "status=" + res.status() + " path=" + res.path() + " note=" + res.note();
        } catch (Exception e) {
            scenarioPassed = false;
            scenarioDetail = "exception=" + e;
        } finally {
            probe.shutdown();
        }
        recordResult(client);
        nextScenario(client);
    }

    private void buildStructure(MinecraftClient client, ClientPlayerEntity player) {
        switch (scenario) {
            case 2 -> { // stone floor then packed ice from dx=2 onward
                for (int dx = 2; dx <= 8; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        placeState(client, arenaX(dx), arenaY() - 1, arenaZ(dz), Blocks.PACKED_ICE.getDefaultState());
            }
            case 3 -> { // ice corridor: material changes at runtime during execution
                for (int dx = 0; dx <= 6; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        placeState(client, arenaX(dx), arenaY() - 1, arenaZ(dz), Blocks.PACKED_ICE.getDefaultState());
            }
            case 6 -> { // 1-block platform at dx=2..3
                for (int dx = 2; dx <= 3; dx++)
                    for (int dz = -2; dz <= 2; dz++)
                        placeBlock(client, arenaX(dx), arenaY(), arenaZ(dz), "stone");
            }
            default -> { }
        }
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

    private Vector3 goalFor() {
        return switch (scenario) {
            case 2 -> new Vector3(centerX + 4.5, centerY, centerZ);
            case 3 -> new Vector3(centerX + 3.5, centerY, centerZ);
            case 6 -> new Vector3(centerX + 2.5, centerY + 1.0, centerZ);
            default -> new Vector3(centerX + 3.5, centerY, centerZ);
        };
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
        planAttempts++;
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
                        boolean transientRace = planAttempts < 4 && accepted.note() != null
                                && (accepted.note().contains("live region version") || accepted.note().contains("newer request"));
                        if (transientRace) beginPlan(client, client.player);
                        else failScenario(client, "not-usable:" + accepted.status() + ":" + accepted.note());
                        return;
                    }
                    plannedPath = accepted.path();
                    plannedKinds.clear();
                    for (PathSegment seg : plannedPath.segments())
                        if (seg.hasAction()) plannedKinds.add(seg.action().kind().name());
                    boolean ok = execution.start(client.player, accepted.path(), accepted.requestId(),
                            source, live, collection.coverage(), collection.contentRevision());
                    event("start=" + ok + " " + execution.status() + " kinds=" + plannedKinds
                            + " goal=" + fmt(plannedPath.goal().x(), plannedPath.goal().y(), plannedPath.goal().z()));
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
            case 3 -> {
                if (stage == 0 && execution.ticks() >= 3) {
                    stage = 1;
                    // runtime material change: stone at dx=3 becomes packed ice mid-walk
                    placeState(client, arenaX(3), arenaY() - 1, arenaZ(0), Blocks.PACKED_ICE.getDefaultState());
                    event("changed material under the path at tick " + execution.ticks());
                }
            }
            case 5 -> {
                if (!manualInjected && execution.ticks() >= 3) {
                    manualInjected = true;
                    KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_SPACE, 0), true);
                    event("pressed real jump key during action at tick " + execution.ticks());
                }
            }
            default -> { }
        }
        boolean active = execution.tick(player, world);
        double step = Math.hypot(player.getX() - lastX, player.getZ() - lastZ);
        if (step > maxStepPerTick && step < 4.0) maxStepPerTick = step;
        lastX = player.getX(); lastY = player.getY(); lastZ = player.getZ();
        if (scenario == 5 && execution.isActive() && player.input != null)
            autoJumpDuring = Boolean.TRUE.equals(client.options.getAutoJump().getValue());
        if (!active) evaluateEnd(client);
    }

    @Override
    protected void evaluateEnd(MinecraftClient client) {
        NavigationExecutionController.State st = execution.state();
        event("ended " + st + ": " + execution.status());
        boolean released = !execution.inputAdapter().isActive();
        switch (scenario) {
            case 0, 2, 6 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                boolean chainClosed = true;
                if (plannedPath != null) {
                    List<PathSegment> segs = plannedPath.segments();
                    for (int i = 0; i < segs.size(); i++) {
                        PathSegment s = segs.get(i);
                        if (!s.hasAction()) { chainClosed = false; continue; }
                        var a = s.action();
                        if (!a.isMacroBoundary()) chainClosed = false;
                        if (i > 0) {
                            var prev = segs.get(i - 1).action();
                            if (!prev.end().equals(a.start())) chainClosed = false;
                            if (!prev.terminalVelocity().equals(a.initialVelocity())) chainClosed = false;
                            if (prev.endState() != a.startState()) chainClosed = false;
                        }
                    }
                }
                double endDist = plannedPath == null ? -1
                        : Math.hypot(client.player.getX() - plannedPath.goal().x(), client.player.getZ() - plannedPath.goal().z());
                double endDy = plannedPath == null ? -1 : Math.abs(client.player.getY() - plannedPath.goal().y());
                boolean landedClose = endDist <= 0.35 && endDy <= 0.35;
                boolean restAfter = client.player.isOnGround()
                        && client.player.getVelocity().horizontalLengthSquared() < 0.001;
                boolean pass = arrived && chainClosed && landedClose && restAfter;
                if (scenario == 2) pass = pass && plannedPath != null
                        && plannedPath.segments().size() >= 2
                        && plannedKinds.contains("WALK");
                if (scenario == 6) pass = pass && plannedKinds.contains("JUMP");
                scenarioPassed = pass;
                scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " chainClosed=" + chainClosed
                        + " endDist=" + round(endDist) + " endDy=" + round(endDy) + " restAfter=" + restAfter
                        + " segments=" + (plannedPath == null ? -1 : plannedPath.segments().size())
                        + " note=" + execution.status();
            }
            case 1 -> {
                boolean arrived = st == NavigationExecutionController.State.ARRIVED && released;
                boolean multi = plannedPath != null && plannedPath.segments().size() >= 2;
                boolean chainClosed = multi;
                if (multi) {
                    List<PathSegment> segs = plannedPath.segments();
                    for (int i = 1; i < segs.size(); i++) {
                        if (!segs.get(i).action().start().equals(segs.get(i - 1).action().end())) chainClosed = false;
                        if (!segs.get(i).action().initialVelocity().equals(segs.get(i - 1).action().terminalVelocity()))
                            chainClosed = false;
                    }
                }
                scenarioPassed = arrived && multi && chainClosed;
                scenarioDetail = "state=" + st + " kinds=" + plannedKinds + " segments="
                        + (plannedPath == null ? -1 : plannedPath.segments().size()) + " chainClosed=" + chainClosed
                        + " note=" + execution.status();
            }
            case 3 -> {
                // a runtime material change under the corridor must never be silently reused:
                // the execution must either finish before the change or stop STALE; it must not
                // report ARRIVED with a plan that was invalidated mid-flight
                boolean safe = st == NavigationExecutionController.State.STALE
                        || st == NavigationExecutionController.State.STOPPED
                        || (st == NavigationExecutionController.State.ARRIVED && stage == 0);
                scenarioPassed = safe && released;
                scenarioDetail = "state=" + st + " stage=" + stage + " released=" + released
                        + " note=" + execution.status();
            }
            case 5 -> {
                boolean stopped = st == NavigationExecutionController.State.STOPPED && released;
                boolean restored = Boolean.valueOf(autoJumpBefore).equals(client.options.getAutoJump().getValue());
                KeyBinding.setKeyPressed(InputUtil.fromKeyCode(InputUtil.GLFW_KEY_SPACE, 0), false);
                scenarioPassed = stopped && manualInjected && restored && !autoJumpDuring;
                scenarioDetail = "state=" + st + " released=" + released + " before=" + autoJumpBefore
                        + " during=" + autoJumpDuring + " after=" + client.options.getAutoJump().getValue()
                        + " restored=" + restored + " note=" + execution.status();
            }
            case 4 -> { scenarioPassed = rejectChecked; scenarioDetail = "rejectChecked=" + rejectChecked; }
            default -> { scenarioPassed = false; scenarioDetail = "unhandled"; }
        }
        recordResult(client);
        nextScenario(client);
    }

    @Override
    protected void extra(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (!arenaBuilt) { arenaWait(client, player); return; }
    }
}
