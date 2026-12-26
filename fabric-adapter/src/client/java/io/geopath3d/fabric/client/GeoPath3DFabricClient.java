package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationExecution;
import io.geopath3d.fabric.FabricEntityObservationSource;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldEventHooks;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.planning.SearchBudget;
import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandManager;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientChunkEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientLifecycleEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientWorldEvents;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.text.Text;

/**
 * PHASE-18 client entry point.
 *
 * Observation mode only: reads the live ClientWorld, plans asynchronously, displays the path.
 * It NEVER moves the player and NEVER modifies the world.
 *
 * Wiring:
 *  - ClientWorldEvents.AFTER_CLIENT_WORLD_CHANGE: world/dimension switch invalidates caches.
 *  - ClientChunkEvents.CHUNK_LOAD / CHUNK_UNLOAD: chunk version bump (chunk replaced/unloaded).
 *  - ClientTickEvents.END_CLIENT_TICK: incremental snapshot slices on the client thread.
 *  - ClientCommandRegistrationCallback: /geopath <x> <y> <z> starts a plan (observation).
 *  - WorldRenderEvents.AFTER_TRANSLUCENT: draws path line + start/goal markers.
 */
public final class GeoPath3DFabricClient implements ClientModInitializer {
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private Vector3 pendingGoal;
    private long pendingRequest = -1;
    private int pendingTicks;
    private long lastWorldChange;
    private final ClientSelfTest selfTest = new ClientSelfTest();
    private final ClientPerfHarness perf = new ClientPerfHarness();
    private final ClientAutoNavSelfTest autoNav = new ClientAutoNavSelfTest();
    private final ClientAutoNavAcceptance acceptance = new ClientAutoNavAcceptance();
    private final ClientPhase20Acceptance phase20 = new ClientPhase20Acceptance();
    private final ClientPhase21Acceptance phase21 = new ClientPhase21Acceptance();
    private final ClientExecPerfHarness execPerf = new ClientExecPerfHarness();
    private final ClientPhase37PerfHarness phase37Perf = new ClientPhase37PerfHarness();
    private final ClientPhase22Calibration phase22cal = new ClientPhase22Calibration();
    private final ClientPhase22Acceptance phase22 = new ClientPhase22Acceptance();
    private final ClientPhase23Acceptance phase23 = new ClientPhase23Acceptance();
    private final ClientPhase24Acceptance phase24 = new ClientPhase24Acceptance();
    private final ClientPhase25Acceptance phase25 = new ClientPhase25Acceptance();
    private final ClientPhase26Acceptance phase26 = new ClientPhase26Acceptance();
    private final ClientPhase29Session phase29Session = new ClientPhase29Session();
    private final ClientPhase27Acceptance phase27 = new ClientPhase27Acceptance();
    private final ClientPhase36Acceptance phase36 = new ClientPhase36Acceptance();
    private final FabricNavigationExecution execution = new FabricNavigationExecution();
    /** Phase-19: observation mode remains the default; auto-walk is opt-in. */
    private boolean autoWalkEnabled = false;
    private long lastAcceptedRequest = -1;
    private RegionVersion lastAcceptedVersion;
    private io.geopath3d.runtime.ChunkCoverage lastAcceptedCoverage;
    private String lastAcceptedRevisionNote = "";
    private long lastAcceptedContentRevision = -1;
    /** Visual perception stays an independent optional module; never required by navigation. */
    public enum VisualMode { OFF, ON_DEMAND, CONTINUOUS }

    @Override public void onInitializeClient() {
        FabricServerSampler.register();
        service = new FabricNavigationService();
        execution.setRecoveryService(service);
        FabricEntityObservationSource sharedObs = new FabricEntityObservationSource(3, 60, 0.02);
        execution.setEntityObservationSource(sharedObs);
        service.setEntityObservationSource(sharedObs);
        // PHASE-24: real client disconnect hook releases input, cancels snapshot/plan handles,
        // bumps generation and invalidates async epoch so late worker results cannot touch a new session.
        io.geopath3d.fabric.FabricClientSessionGuard.setListener(reason -> {
            execution.onDisconnect(reason);
            if (service != null) service.cancelActive();
            reportAutoJumpRestore();
            // A new user navigation request is required before any new execution may start:
            // clear pending plan state so it never auto-starts on reconnect.
            pendingGoal = null;
            pendingRequest = -1;
            if (collection != null) { collection.cancel(); collection = null; }
        });
        net.fabricmc.fabric.api.client.networking.v1.ClientPlayConnectionEvents.DISCONNECT.register(
                (handler, client) -> client.execute(() -> {
                    execution.onDisconnect("connection-event-disconnect");
                    if (service != null) service.cancelActive();
                    reportAutoJumpRestore();
                    pendingGoal = null;
                    pendingRequest = -1;
                    if (collection != null) { collection.cancel(); collection = null; }
                }));
        // Hook capabilities: these listeners are installed here (registration itself proves the
        // event is wired); the network-handler mixin marks itself from its static initializer.
        FabricWorldEventHooks.markWorldEventsRegistered();
        FabricWorldEventHooks.markChunkEventsRegistered();
        ClientWorldEvents.AFTER_CLIENT_WORLD_CHANGE.register((client, world) -> onWorldChanged(world));
        ClientChunkEvents.CHUNK_LOAD.register((world, chunk) ->
                FabricWorldEventHooks.onChunkLoad(world, chunk.getPos().x, chunk.getPos().z));
        ClientChunkEvents.CHUNK_UNLOAD.register((world, chunk) ->
                FabricWorldEventHooks.onChunkUnload(world, chunk.getPos().x, chunk.getPos().z));
        ClientTickEvents.END_CLIENT_TICK.register(this::onClientTick);
        // PHASE-22: client lifecycle termination restores the player's original auto-jump setting.
        ClientLifecycleEvents.CLIENT_STOPPING.register(client -> {
            execution.release();
            if (execution.inputAdapter().autoJumpRestoreFailures() > 0
                    || execution.inputAdapter().autoJumpRestoreDiagnostic() != null) {
                io.geopath3d.fabric.FabricClientDiagnostics.record("client-stopping", execution.inputAdapter());
            }
        });
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registryAccess) -> {
            var root = ClientCommandManager.literal("geopath");
            root.then(ClientCommandManager.literal("goto")
                    .then(ClientCommandManager.argument("x", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                            .then(ClientCommandManager.argument("y", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                                    .then(ClientCommandManager.argument("z", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                                            .executes(ctx -> {
                                                double x = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "x");
                                                double y = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "y");
                                                double z = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "z");
                                                startPlan(ctx.getSource().getClient(), new Vector3(x, y, z));
                                                return 1;
                                            })))));
            root.then(ClientCommandManager.literal("stop")
                    .executes(ctx -> { stopAuto(ctx.getSource().getClient()); return 1; }));
            root.then(ClientCommandManager.literal("resume")
                    .executes(ctx -> { resumeAuto(ctx.getSource().getClient()); return 1; }));
            root.then(ClientCommandManager.literal("auto")
                    .then(ClientCommandManager.literal("on")
                            .executes(ctx -> { autoWalkEnabled = true; send(ctx.getSource().getClient(), "auto-walk ON (observation mode still available)"); return 1; }))
                    .then(ClientCommandManager.literal("off")
                            .executes(ctx -> { autoWalkEnabled = false; stopAuto(ctx.getSource().getClient()); return 1; })));
            root.then(ClientCommandManager.literal("visual")
                    .then(ClientCommandManager.literal("off")
                            .executes(ctx -> { VisualModeState.set(VisualModeState.Mode.OFF); send(ctx.getSource().getClient(), "visual OFF"); return 1; }))
                    .then(ClientCommandManager.literal("on_demand")
                            .executes(ctx -> { VisualModeState.set(VisualModeState.Mode.ON_DEMAND); send(ctx.getSource().getClient(), "visual ON_DEMAND (optional; not required for navigation)"); return 1; }))
                    .then(ClientCommandManager.literal("continuous")
                            .executes(ctx -> { VisualModeState.set(VisualModeState.Mode.CONTINUOUS); send(ctx.getSource().getClient(), "visual CONTINUOUS (optional; not required for navigation)"); return 1; })));
            dispatcher.register(root);
        });
        WorldRenderEvents.AFTER_TRANSLUCENT.register(PathRenderer::render);
        HudOverlay.register();
    }

    private void onWorldChanged(ClientWorld world) {
        lastWorldChange = System.nanoTime();
        execution.release();
        reportAutoJumpRestore();
        lastAcceptedRequest = -1;
        lastAcceptedVersion = null;
        lastAcceptedCoverage = null;
        if (service != null) service.cancelActive();
        collection = null;
        pendingGoal = null;
        pendingRequest = -1;
        if (world != null) {
            var caps = FabricWorldEventHooks.capabilities();
            if (!caps.complete()) send(MinecraftClient.getInstance(), "world hooks incomplete (" + caps.missing()
                    + "); auto navigation will refuse to start");
        }
        source = world == null ? null : new FabricWorldStateSource(world);
        PathRenderer.clear();
    }

    private void startPlan(MinecraftClient client, Vector3 goal) {
        if (client.world == null || client.player == null) return;
        if (source == null || source.world() != client.world) onWorldChanged(client.world);
        // request region: start, goal, player box and a safety margin, capped to loaded chunks later
        PlayerState player = FabricPlayerStateAdapter.capture(client.player);
        if (!player.groundNavigationEligible()) {
            client.player.sendMessage(Text.literal("[GeoPath3D] player state not eligible for ground navigation"), false);
            return;
        }
        int margin = 4;
        int minX = (int) Math.floor(Math.min(player.x(), goal.x())) - margin;
        int maxX = (int) Math.ceil(Math.max(player.x(), goal.x())) + margin;
        int minZ = (int) Math.floor(Math.min(player.z(), goal.z())) - margin;
        int maxZ = (int) Math.ceil(Math.max(player.z(), goal.z())) + margin;
        int minY = (int) Math.floor(Math.min(player.y(), goal.y())) - 4;
        int maxY = (int) Math.ceil(Math.max(player.y(), goal.y())) + 4;
        if (execution.isActive()) {
            execution.stop();
            reportAutoJumpRestore();
            send(client, "new navigation request: previous auto-walk stopped, input released");
        }
        pendingGoal = goal;
        // PHASE-36: do not pre-allocate a request id here. submitDynamic() allocates its own id
        // inside NavigationCoordinator; the old pendingRequest never matched the accepted result,
        // so /geopath goto + auto on silently never started auto-walk.
        pendingRequest = -1;
        pendingTicks = 0;
        collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 4096, client.player);
        PathRenderer.setStatus("collecting...");
    }

    private void send(MinecraftClient client, String msg) {
        if (client != null && client.player != null) client.player.sendMessage(Text.literal("[GeoPath3D] " + msg), false);
    }

    private void stopAuto(MinecraftClient client) {
        execution.stop();
        reportAutoJumpRestore();
        PathRenderer.setStatus("stopped");
        send(client, "auto navigation stopped; input released");
    }

    /** PHASE-22/36: surfaces any auto-jump restore failure once per distinct diagnostic. */
    private String lastAutoJumpReported;
    private void reportAutoJumpRestore() {
        String diag = execution.inputAdapter().autoJumpRestoreDiagnostic();
        if (diag == null) { lastAutoJumpReported = null; return; }
        if (diag.equals(lastAutoJumpReported)) return;
        lastAutoJumpReported = diag;
        io.geopath3d.fabric.FabricClientDiagnostics.record("auto-jump", execution.inputAdapter());
        send(MinecraftClient.getInstance(), diag);
    }

    private void resumeAuto(MinecraftClient client) {
        if (client.world == null || client.player == null) return;
        boolean ok = execution.resume(client.player, client.world);
        send(client, ok ? "resumed" : "resume rejected: " + execution.status());
    }

    private void onClientTick(MinecraftClient client) {
        // PHASE-27: advance the single absolute client tick clock once per END_CLIENT_TICK;
        // observations, plans, recovery and execution all read the same tick axis.
        io.geopath3d.runtime.TickClock.advance();
        // PHASE-29: session mode drives ONLY the session manager so harness instances never run twice
        if (ClientPhase29Session.enabled()) { phase29Session.tick(client); return; }
        selfTest.tick(client);
        autoNav.tick(client);
        acceptance.tick(client);
        phase20.tick(client);
        phase21.tick(client);
        execPerf.tick(client);
        phase37Perf.tick(client);
        phase22cal.tick(client);
        phase22.tick(client);
        phase23.tick(client);
        phase24.tick(client);
        phase25.tick(client);
        phase26.tick(client);
        phase27.tick(client);
        phase36.tick(client);
        if (ClientPerfHarness.enabled()) {
            perf.tick(client);
            if (perf.done() && client.world != null) { perf.write(); client.scheduleStop(); }
        }
        // PHASE-19: death / leaving world / dimension change must stop and release input at once.
        if (client.world == null || client.player == null) {
            execution.release();
            reportAutoJumpRestore();
            if (source != null) onWorldChanged(null);
            return;
        }
        if (client.player.isDead() || client.player.getHealth() <= 0f) {
            // PHASE-36: recovery sets the controller to STALE while the recovery episode is
            // active, so checking controller.state() alone skipped the release and let recovery
            // keep driving a dead player. Use isRecovering()/isActive() instead.
            if (execution.isRecovering() || execution.state() == NavigationExecutionController.State.RUNNING
                    || execution.state() == NavigationExecutionController.State.READY
                    || execution.state() == NavigationExecutionController.State.PAUSED) {
                execution.release();
                reportAutoJumpRestore();
                send(client, "player died; auto navigation stopped");
            }
        }
        if (source == null || source.world() != client.world) { onWorldChanged(client.world); return; }
        // Execute the current path first (auto-walk is opt-in; observation mode stays default).
        // PHASE-23: while a recovery episode is active the execution drives braking/airborne/
        // replanning itself and reports its recovery state.
        if (execution.isRecovering()) {
            try { execution.tick(client.player, client.world); } catch (RuntimeException ex) {
                execution.release(); send(client, "execution error: " + ex);
            }
            PathRenderer.setStatus("recover " + execution.recoveryState() + ": " + execution.status());
        } else if (execution.state() == NavigationExecutionController.State.RUNNING
                || execution.state() == NavigationExecutionController.State.READY) {
            // PHASE-36: start() leaves the controller READY; the client entry must tick READY too,
            // otherwise a normal /geopath goto + auto on never advances to RUNNING and the
            // injected input keeps swallowing the real keyboard forever.
            try { execution.tick(client.player, client.world); } catch (RuntimeException ex) {
                execution.release(); send(client, "execution error: " + ex);
            }
            PathRenderer.setStatus("exec " + execution.state() + ": " + execution.status());
        } else if (execution.state() == NavigationExecutionController.State.PAUSED) {
            PathRenderer.setStatus("exec PAUSED: " + execution.status());
        } else if (execution.lastRecoveryFailure() != null) {
            PathRenderer.setStatus("recovery failed: " + execution.lastRecoveryFailure());
        }
        if (collection == null || pendingGoal == null) return;
        // client thread: bounded slice per tick (never a full-world scan in one tick)
        boolean done = collection.collectSlice(4096);
        pendingTicks++;
        if (collection.isCancelled()) { collection = null; pendingGoal = null; return; }
        if (collection.inconsistency() != null) {
            send(client, "collection invalidated: " + collection.inconsistency() + "; restarting");
            // restart from the current live region
            startPlan(client, pendingGoal);
            return;
        }
        if (!done) { PathRenderer.setStatus("collecting " + collection.scannedBlocks() + " blocks"); return; }
        PlayerState player = FabricPlayerStateAdapter.capture(client.player);
        FabricWorldSnapshotService doneCollection = collection;
        collection = null;
        Vector3 goal = pendingGoal;
        pendingGoal = null;
        long reqId = pendingRequest;
        // PHASE-26: normal path planning goes through the dynamic time-expanded branch whenever
        // the entity observation source is available; recovery replanning uses the same branch.
        long nowTick = execution.ticks();
        service.submitDynamic(doneCollection, player, goal, 0.5, SearchBudget.unlimited(),
                client.world, nowTick).thenAccept(res -> {
            // completion is delivered on the planner thread; final gate runs on the client thread
            client.execute(() -> {
                if (client.world == null || client.player == null) return;
                PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                RegionVersion live = service.currentRegionVersion(doneCollection);
                var accepted = service.acceptResult(res, client.world, now, live,
                        String.valueOf(client.world.getRegistryKey()),
                        io.geopath3d.runtime.DynamicRevision.current());
                PathRenderer.accept(accepted, now, doneCollection);
                if (accepted != null && accepted.usable()) {
                    lastAcceptedRequest = accepted.requestId();
                    lastAcceptedVersion = live;
                    lastAcceptedCoverage = doneCollection.coverage();
                    lastAcceptedContentRevision = doneCollection.contentRevision();
                    send(client, "path USABLE; " + (autoWalkEnabled ? "starting auto-walk" : "observation only (use /geopath auto on to walk)"));
                    if (autoWalkEnabled) {
                        boolean started = execution.start(client.player, accepted.path(), accepted.requestId(),
                                source, live, lastAcceptedCoverage, lastAcceptedContentRevision,
                                accepted.timedPath(), accepted.dynamicRevision());
                        if (!started) {
                            send(client, "auto-walk rejected: " + execution.status());
                        }
                    }
                } else if (accepted != null) {
                    send(client, "path " + accepted.status() + ": " + accepted.note());
                }
            });
        });
    }
}
