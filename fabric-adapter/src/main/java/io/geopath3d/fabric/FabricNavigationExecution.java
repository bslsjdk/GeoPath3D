package io.geopath3d.fabric;

import io.geopath3d.math.Vector3;
import io.geopath3d.geometry.AABB;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.ObservationResult;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.ChunkKey;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.RecoverySession;
import io.geopath3d.runtime.RecoveryState;
import io.geopath3d.runtime.ReplanFailureReason;
import io.geopath3d.runtime.WorldStateSource;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-19: Fabric binding for the Minecraft-free {@link NavigationExecutionController}.
 *
 * Client thread only. Per tick it:
 *  1. captures the REAL player state (feet, box, onGround, water/fly/swim/vehicle);
 *  2. checks the live world identity, dimension, region version and chunk coverage;
 *  3. checks front collision risk and ground support using the live world + player ShapeContext;
 *  4. feeds all of that to the controller and applies the returned intent through
 *     {@link PlayerInputAdapter} (normal vanilla movement, no coordinate writes);
 *  5. releases the input on every non-RUNNING state (arrival, stale, failed, stopped, pause).
 *
 * The controller is pure core code; this class only adapts live Minecraft facts into it.
 */
public final class FabricNavigationExecution {
    private final PlayerInputAdapter input = new PlayerInputAdapter();
    private final NavigationExecutionController controller = new NavigationExecutionController();
    private FabricWorldStateSource source;
    private ClientWorld world;
    private String dimension;
    private RegionVersion startVersion;
    private java.util.Set<ChunkKey> pathChunks = java.util.Set.of();
    private ChunkCoverage coverage;
    private long requestId;
    private boolean pausedNeedsRevalidate;
    private String lastStatus = "idle";
    private int ticks;
    private int execTicksSinceStart;
    // PHASE-27: schedule + dynamic revision the accepted plan was validated against
    private io.geopath3d.runtime.TimedPath plannedTimedPath;
    private long plannedDynamicRevision = -1;
    private long executionStartTick = -1;
    public io.geopath3d.runtime.TimedPath plannedTimedPath() { return plannedTimedPath; }
    public long executionStartTick() { return executionStartTick; }
    // PHASE-23: runtime recovery after a valid invalidation (brake / airborne / replan)
    private FabricRuntimeRecovery recovery;
    private FabricNavigationService recoveryService;
    private int recoveryEpisodes;
    private int recoveryResumes;
    // PHASE-24 per-tick recovery diagnostics (for independent client calibration)
    private long recoveryStartTick;
    private long lastRecoveryTotalTicks;
    private long lastRecoveryFirstTickNanos;
    private long maxRecoveryFirstTickNanos;
    private double maxBrakeStartPositionError;
    private int localSnapshotSlices;
    private long lastRecoveryEnvelopeVersion;
    private long lastRecoveryChunkLifecycle;
    private List<FabricRuntimeRecovery.TraceRow> lastRecoveryTrace = List.of();
    public List<FabricRuntimeRecovery.TraceRow> lastRecoveryTrace() { return lastRecoveryTrace; }
    private ReplanFailureReason lastRecoveryFailure;
    private int recoveryFailureCount;
    /** PHASE-24: process-wide client session epoch; incremented on every real disconnect so async callbacks from before disconnect can never start/modify execution. */
    private static final java.util.concurrent.atomic.AtomicLong SESSION_EPOCH = new java.util.concurrent.atomic.AtomicLong(1);
    public static long sessionEpoch() { return SESSION_EPOCH.get(); }
    public int recoveryFailureCount() { return recoveryFailureCount; }
    private String lastRecoveryFailureDetail = "";
    private String lastStaleSkippedRecoveryReason = "";
    // PHASE-25: dynamic entity observation source (client thread only) + last revision seen
    private FabricEntityObservationSource entitySource;
    private long lastEntityRevision = DynamicRevision.current();
    private ObservationResult.Status lastObservationStatus = ObservationResult.Status.NOT_INITIALIZED;
    private ObservationResult lastObservationResult = ObservationResult.notInitialized();
    private volatile List<EntityObservation> lastObservations = List.of();
    public void setEntityObservationSource(FabricEntityObservationSource src) { this.entitySource = src; }
    public FabricEntityObservationSource entityObservationSource() { return entitySource; }
    public ObservationResult.Status lastObservationStatus() { return lastObservationStatus; }
    public List<EntityObservation> lastEntityObservations() { return lastObservations; }
    public long lastEntityRevision() { return io.geopath3d.runtime.DynamicRevision.current(); }
    public String lastStaleSkippedRecoveryReason() { return lastStaleSkippedRecoveryReason; }
    private long lastRecoveryGeneration;
    private boolean epochDisconnected;
    /**
     * PHASE-26 P1-5: DynamicRevision bumps only when the new observation deviates beyond the
     * accumulated prediction-error envelope of the previous observation (or the entity set /
     * capability / velocity changes materially). Noise inside the error envelope does not
     * invalidate a prediction; genuine deviation beyond it does.
     */
    private boolean revisionThresholdExceeded(List<EntityObservation> current, long nowTick) {
        if (current.size() != lastObservations.size()) return true;
        Map<Long, EntityObservation> prev = new HashMap<>();
        for (EntityObservation o : lastObservations) prev.put(o.entityId(), o);
        for (EntityObservation o : current) {
            EntityObservation p = prev.get(o.entityId());
            if (p == null) return true;
            if (!p.motionCapability().equals(o.motionCapability())) return true;
            double err;
            try {
                var pred = p.predict(nowTick);
                err = pred.errorAt(nowTick);
                if (!Double.isFinite(err)) return true; // UNKNOWN/expired: any change is material
                var expected = pred.transformAt(nowTick).translation();
                if (expected.distance(o.position()) > err + 0.05) return true;
            } catch (RuntimeException ex) {
                return true; // expired prediction: re-observation is material
            }
            if (p.velocity().distance(o.velocity()) > 0.05) return true;
        }
        return false;
    }
    // PHASE-26 P0-4: RUNNING-state dynamic monitor (blocks old control before it is applied)
    private final RunningDynamicMonitor dynamicMonitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
    private long acceptedDynamicRevision = -1;
    private String lastDynamicRisk = "";
    public String lastDynamicRisk() { return lastDynamicRisk; }
    /** PHASE-26: the action macro currently executing (null when none). */
    public io.geopath3d.action.Action currentAction() { return controller.currentAction(); }
    /** PHASE-26: dynamic revision captured when the current execution was accepted. */
    public long acceptedDynamicRevision() { return acceptedDynamicRevision; }

    public NavigationExecutionController.State state() { return controller.state(); }
    public String status() { return lastStatus; }
    public int currentWaypointIndex() { return controller.currentWaypointIndex(); }
    public Vector3 currentWaypoint() { return controller.currentWaypoint(); }
    public NavigationExecutionController controller() { return controller; }
    /** Per-execution tick counter since start() (kept for Phase 19-26 harnesses). */
    public int ticks() { return execTicksSinceStart; }
    /** PHASE-27: absolute client tick from the shared TickClock (planning/observation/execution axis). */
    public long absoluteTick() { return io.geopath3d.runtime.TickClock.current(); }
    public void setRecoveryService(FabricNavigationService service) { this.recoveryService = service; }
    public boolean isRecovering() { return recovery != null && recovery.isRecovering(); }
    public RecoveryState recoveryState() { return recovery == null ? RecoveryState.RUNNING : recovery.state(); }
    public ReplanFailureReason lastRecoveryFailure() { return lastRecoveryFailure; }
    public String lastRecoveryFailureDetail() { return lastRecoveryFailureDetail; }
    public int recoveryEpisodes() { return recoveryEpisodes; }
    public int recoveryResumes() { return recoveryResumes; }
    public long recoveryGeneration() { return recovery == null ? 0 : recovery.generation(); }
    public long lastRecoveryGeneration() { return lastRecoveryGeneration; }
    public int recoveryStaleGenerations() { return recovery == null ? 0 : recovery.generationStaleCount(); }

    public boolean isActive() { return controller.isActive() || isRecovering(); }

    /**
     * Client thread: starts execution of a validated path accepted for the current world.
     * Returns false (and releases input) if any safety precondition fails.
     */
    public boolean start(ClientPlayerEntity player, Path path, long requestId,
                         FabricWorldStateSource source, RegionVersion regionVersion,
                         ChunkCoverage coverage, long snapshotRevision) {
        if (player == null || path == null || source == null || regionVersion == null || coverage == null)
            throw new IllegalArgumentException("player, path, source, version and coverage required");
        // PHASE-27: capture the planned schedule BEFORE release() clears it (release() nulls the
        // planned fields; capturing afterwards made the schedule/dynamic gate a no-op in the
        // real client).
        final io.geopath3d.runtime.TimedPath gateTimedPath = plannedTimedPath;
        final long gateDynamicRevision = plannedDynamicRevision;
        release();
        if (path.validationStatus() != Path.ValidationStatus.VALID) {
            lastStatus = "rejected: path not validated";
            return false;
        }
        if (!regionVersion.reliable()) {
            lastStatus = "rejected: region version unreliable";
            return false;
        }
        if (path.environmentRevision() != snapshotRevision) {
            // The path was planned against a different snapshot content revision; do not start.
            lastStatus = "rejected: path revision mismatch";
            return false;
        }
        // PHASE-27: the plan's schedule and dynamic revision must still be valid at start time.
        long nowAbs = io.geopath3d.runtime.TickClock.current();
        if (gateTimedPath != null || gateDynamicRevision >= 0) {
            // PHASE-27: a plan may start later than its planned start as long as the WHOLE
            // shifted schedule is re-validated against the current observations below. The
            // lead bound just limits how stale the timing may be (revalidation is the gate).
            var gate = io.geopath3d.runtime.PlanScheduleGate.validate(gateTimedPath,
                    nowAbs, gateDynamicRevision, io.geopath3d.runtime.DynamicRevision.current(), 600);
            if (!gate.accepted()) {
                lastStatus = "rejected: " + gate.reason();
                lastDynamicRisk = gate.reason();
                return false;
            }
            // A plan proven at planStartTick executed later is NOT automatically safe: the
            // entity positions at the shifted absolute ticks differ. Re-validate the WHOLE
            // shifted schedule against FRESH observations (taken now, not the last execution
            // tick's — the executor does not tick while the plan is computed on the worker).
            if (gateTimedPath != null) {
                long shift = nowAbs - gateTimedPath.planStartTick();
                if (shift > 0) {
                    ObservationResult fresh = observeNow(source.world(), player, nowAbs);
                    if (fresh == null) {
                        lastStatus = "rejected: shifted schedule unsafe: dynamic observation unavailable";
                        lastDynamicRisk = "dynamic observation unavailable at start";
                        return false;
                    }
                    var freshObs = fresh.observations();
                    // material change since the plan's snapshot -> revision gate already rejects;
                    // here we only need the latest positions for the shifted revalidation
                    lastObservations = freshObs;
                    lastObservationStatus = fresh.status();
                    String why = revalidateShiftedSchedule(gateTimedPath, shift, path, source);
                    if (why != null) {
                        lastStatus = "rejected: shifted schedule unsafe: " + why;
                        lastDynamicRisk = why;
                        return false;
                    }
                }
            }
        }
        lastEntityRevision = io.geopath3d.runtime.DynamicRevision.current();
        acceptedDynamicRevision = gateDynamicRevision >= 0 ? gateDynamicRevision : lastEntityRevision;
        epochDisconnected = false;
        this.source = source;
        cachedLiveVersion = null;
        cachedLiveEnv = Long.MIN_VALUE;
        this.world = source.world();
        this.dimension = String.valueOf(world.getRegistryKey());
        this.coverage = coverage;
        this.pathChunks = pathChunks(path, regionVersion);
        // Scope the execution token to the path's chunks, matching the live per-tick check.
        // (The acceptance gate also compares only these chunks; a whole-region token would
        // never match the per-tick path-scoped capture and would stale on the first tick.)
        RegionVersion scoped = regionVersion.subset(pathChunks);
        this.startVersion = scoped;
        this.requestId = requestId;
        // PHASE-27: execution/observation/planning share the single absolute client TickClock.
        // Resetting a local counter to 0 here used to break the schedule relationship
        // t_actionStart = t_plannedStart + sum(d_i + w_i) and observation tick alignment.
        this.plannedTimedPath = gateTimedPath;
        this.plannedDynamicRevision = gateDynamicRevision;
        this.execTicksSinceStart = 0;
        this.ticks = (int) io.geopath3d.runtime.TickClock.current();
        this.executionStartTick = io.geopath3d.runtime.TickClock.current();
        this.pausedNeedsRevalidate = false;
        try {
            controller.start(new NavigationExecutionController.ExecutionHandle(requestId, path,
                    world, dimension, scoped, coverage));
            input.begin(player);
        } catch (RuntimeException e) {
            lastStatus = "rejected: " + e.getMessage();
            release();
            return false;
        }
        lastStatus = "started";
        return true;
    }

    /**
     * PHASE-27: start with the plan's timed schedule and the dynamic revision it was validated
     * against. The schedule gate (missed plan start, changed dynamic revision) runs before any
     * control is issued; a rejected plan leaves input released.
     */
    public boolean start(ClientPlayerEntity player, Path path, long requestId,
                         FabricWorldStateSource source, RegionVersion regionVersion,
                         ChunkCoverage coverage, long snapshotRevision,
                         io.geopath3d.runtime.TimedPath timedPath, long dynamicRevision) {
        this.plannedTimedPath = timedPath;
        this.plannedDynamicRevision = dynamicRevision;
        return start(player, path, requestId, source, regionVersion, coverage, snapshotRevision);
    }

    /** PHASE-27: fresh observation at the start gate (client thread). Null when unavailable. */
    private ObservationResult observeNow(ClientWorld w, ClientPlayerEntity player, long nowAbs) {
        if (entitySource == null || w == null || player == null) return null;
        try {
            var box = FabricPlayerStateAdapter.capture(player).box();
            // PHASE-33: same ROI bounds as FabricNavigationService.submitDynamic (never narrower),
            // so a gate observation never drops entities that the planner observed.
            var roi = AABB.of(box.minX() - 8, box.minY() - 6, box.minZ() - 8,
                    box.maxX() + 12, box.maxY() + 8, box.maxZ() + 12);
            return entitySource.observeResult(w, nowAbs, roi);
        } catch (RuntimeException ex) {
            return null;
        }
    }

    /**
     * PHASE-27: re-validates a schedule shifted by {@code shift} ticks against the current
     * observations. Every step (including WAIT) must remain safe at its shifted absolute ticks
     * and every relevant obstacle's prediction window must cover the shifted schedule.
     * Returns null when safe, else the reason.
     */
    private String revalidateShiftedSchedule(io.geopath3d.runtime.TimedPath tp, long shift, Path path, FabricWorldStateSource gateSource) {
        // the gate runs BEFORE this.source/world/dimension are assigned: use the parameters
        ClientWorld gateWorld = gateSource == null ? null : gateSource.world();
        if (gateWorld == null) return "no world";
        if (path.movementProfile() == null) return "no profile";
        long nowAbs = io.geopath3d.runtime.TickClock.current();
        List<io.geopath3d.dynamic.DynamicObstacle> obstacles =
                io.geopath3d.runtime.DynamicAdapter.obstacles(lastObservations, gateWorld,
                        String.valueOf(gateWorld.getRegistryKey()), nowAbs);
        // PHASE-33: check each shifted step at its absolute future start tick over the fresh
        // observations' horizon window (never pass future tick t as the monitor's "now" tick,
        // which misclassified future steps as expired-now predictions).
        long horizon = entitySource != null ? entitySource.horizonTicks() : 240;
        long windowEnd = nowAbs + horizon;
        var monitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
        for (var step : tp.steps()) {
            long stepStart = step.startTick() + shift;
            var v = monitor.checkFutureStep(step.action(), stepStart, windowEnd, path.movementProfile(), obstacles);
            if (v.risk()) return "step " + step.action().kind() + " at tick " + stepStart + ": " + v.reason();
        }
        return null;
    }

    /**
     * PHASE-36: exception-safe tick wrapper. If anything in the control path throws (live-world
     * read, observation, controller or input application), the injected input is released and
     * the execution is aborted; a previous tick's injected forward input must never keep driving
     * the player after an exception. Also stops immediately when the player is dead.
     */
    public boolean tick(ClientPlayerEntity player, ClientWorld currentWorld) {
        long __t0 = io.geopath3d.runtime.PerfTrace.begin();
        long __a0 = io.geopath3d.runtime.PerfTrace.allocNow();
        long __c0 = io.geopath3d.runtime.PerfTrace.cpuNow();
        try { return tickOuter(player, currentWorld); }
        finally { io.geopath3d.runtime.PerfTrace.record("exec_tick", __t0, __a0, __c0); }
    }

    private boolean tickOuter(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (player != null && (player.isDead() || player.getHealth() <= 0f)) {
            abort(NavigationExecutionController.State.STALE, "player died");
            return false;
        }
        try {
            return tickInternal(player, currentWorld);
        } catch (RuntimeException ex) {
            input.release();
            if (recovery != null) {
                try { recovery.abort("execution error: " + ex); } catch (RuntimeException ignored) { }
                recovery = null;
            }
            try {
                if (controller.isActive())
                    controller.abort(NavigationExecutionController.State.FAILED, "execution error: " + ex);
            } catch (RuntimeException ignored) { }
            lastStatus = "execution error: " + ex;
            return false;
        }
    }

    /** Client thread: one control tick. Returns true while execution is active. */
    private boolean tickInternal(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (epochDisconnected) {
            input.release();
            return false;
        }
        // PHASE-33: keep ticks on the absolute client clock even while recovery drives input
        this.ticks = (int) io.geopath3d.runtime.TickClock.current();
        // PHASE-23: a recovery episode drives the real input itself until the new plan is safely
        // committed or the recovery fails explicitly.
        if (recovery != null && recovery.isRecovering()) {
            return tickRecovery(player, currentWorld);
        }
        if (recovery != null && recovery.state() == RecoveryState.FAILED) {
            lastRecoveryFailure = recovery.failure();
            recoveryFailureCount++;
            lastRecoveryFailureDetail = recovery.failureDetail();
            lastStatus = "recovery failed: " + recovery.failure() + " " + recovery.failureDetail();
            recovery = null;
            input.release();
            return false;
        }
        if (controller.state() == NavigationExecutionController.State.IDLE
                || controller.state() == NavigationExecutionController.State.ARRIVED
                || controller.state() == NavigationExecutionController.State.FAILED
                || controller.state() == NavigationExecutionController.State.STALE
                || controller.state() == NavigationExecutionController.State.STOPPED) {
            input.release();
            return false;
        }
        if (player == null || currentWorld == null || currentWorld != world) {
            abort(NavigationExecutionController.State.STALE, "world gone or changed");
            return false;
        }
        // PHASE-27: absolute client tick from the shared clock (advanced once per END_CLIENT_TICK)
        ticks = (int) io.geopath3d.runtime.TickClock.current();
        execTicksSinceStart++;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        // PHASE-25: observe dynamic entities in the corridor region each tick (client thread);
        // material changes bump the global DynamicRevision so recovery/envelope gates react.
        if (entitySource != null) {
            long __e0 = io.geopath3d.runtime.PerfTrace.begin();
            long __ea = io.geopath3d.runtime.PerfTrace.allocNow();
            long __ec = io.geopath3d.runtime.PerfTrace.cpuNow();
            try {
                var box = ps.box();
                var roi = AABB.of(box.minX() - 6, box.minY() - 4, box.minZ() - 6,
                        box.maxX() + 10, box.maxY() + 6, box.maxZ() + 10);
                ObservationResult res = entitySource.observeResult(currentWorld, ticks, roi);
                lastObservationResult = res;
                var obs = res.observations();
                // PHASE-26: observation outcome is explicit — a failure/expired/missing result is
                // NOT "no entities"; it is recorded and gates RUNNING execution below.
                lastObservationStatus = res.status();
                boolean materiallyChanged = revisionThresholdExceeded(obs, ticks);
                if (materiallyChanged) {
                    lastObservations = obs;
                    lastEntityRevision = DynamicRevision.bump();
                    acceptedDynamicRevision = Math.max(acceptedDynamicRevision, lastEntityRevision);
                }
            } catch (RuntimeException ex) {
                lastObservationStatus = ObservationResult.Status.FAILED;
                lastObservationResult = ObservationResult.failed("entity observation failed");
            } finally {
                io.geopath3d.runtime.PerfTrace.record("entity_observe", __e0, __ea, __ec);
            }
        }
        // PHASE-26 P0-4: RUNNING dynamic gate runs BEFORE the controller's new control is applied.
        // Any risk blocks the old trajectory: input is released first, the controller is marked
        // STALE and recovery (or an explicit failure) takes over.
        if (controller.state() == NavigationExecutionController.State.RUNNING
                && controller.currentAction() != null && entitySource != null) {
            long __g0 = io.geopath3d.runtime.PerfTrace.begin();
            long __ga = io.geopath3d.runtime.PerfTrace.allocNow();
            long __gc = io.geopath3d.runtime.PerfTrace.cpuNow();
            try {
            var profile = controller.handle() == null ? null : controller.handle().path().movementProfile();
            var action = controller.currentAction();
            String riskReason = null;
            if (RunningDynamicMonitor.observationBlocked(lastObservationResult)) {
                riskReason = "dynamic observation " + lastObservationStatus;
            } else if (profile != null) {
                var obstacles = lastObservations.isEmpty() ? java.util.List.<io.geopath3d.dynamic.DynamicObstacle>of()
                        : DynamicAdapter.obstacles(lastObservations, currentWorld, dimension, ticks);
                var verdict = dynamicMonitor.check(action, controller.actionTick(), ticks,
                        ticks + 60, profile, obstacles);
                if (verdict.risk()) riskReason = verdict.reason();
                else acceptedDynamicRevision = lastEntityRevision; // revalidated against current observations
            }
            if (riskReason != null) {
                lastDynamicRisk = riskReason;
                input.release();
                controller.abort(NavigationExecutionController.State.STALE, "dynamic risk: " + riskReason);
                lastStatus = "invalidated: dynamic risk: " + riskReason;
                if (recoveryService != null) beginRecovery(player, currentWorld, "dynamic risk: " + riskReason);
                return isRecovering();
            }
            } finally {
                io.geopath3d.runtime.PerfTrace.record("dynamic_gate", __g0, __ga, __gc);
            }
        }
        // live facts for the controller
        long __q0 = io.geopath3d.runtime.PerfTrace.begin();
        long __qa = io.geopath3d.runtime.PerfTrace.allocNow();
        long __qc = io.geopath3d.runtime.PerfTrace.cpuNow();
        boolean frontBlocked = isFrontBlocked(player, currentWorld);
        boolean supported = hasGroundSupport(player, currentWorld);
        RegionVersion live = livePathVersion();
        boolean covOk = coverage.covers(ps.box());
        boolean manual = input.pollManualTakeover();
        // The change batch must cover the whole gap since the last accepted baseline
        // (the controller adopts a new baseline after an unrelated change).
        long since = controller.handle() == null ? startVersion.environmentVersion()
                : controller.handle().regionVersion().environmentVersion();
        var range = source.changesBetween(since);
        var vel = player.getVelocity();
        io.geopath3d.runtime.PerfTrace.record("world_query", __q0, __qa, __qc);
        long __k0 = io.geopath3d.runtime.PerfTrace.begin();
        long __ka = io.geopath3d.runtime.PerfTrace.allocNow();
        long __kc = io.geopath3d.runtime.PerfTrace.cpuNow();
        NavigationExecutionController.Output out;
        try {
            out = controller.tick(new NavigationExecutionController.Input(ps, world, dimension,
                    live, frontBlocked, supported, covOk, manual, System.nanoTime(),
                    range.changes(), range.complete(), range, vel.x, vel.y, vel.z));
        } finally {
            io.geopath3d.runtime.PerfTrace.record("controller_tick", __k0, __ka, __kc);
        }
        lastStatus = out.note();
        if (out.state() == NavigationExecutionController.State.STALE) {
            String diff = liveDiff();
            if (diff != null && !diff.isEmpty()) lastStatus = lastStatus + " [" + diff + "]";
        }
        long __i0 = io.geopath3d.runtime.PerfTrace.begin();
        long __ia = io.geopath3d.runtime.PerfTrace.allocNow();
        long __ic = io.geopath3d.runtime.PerfTrace.cpuNow();
        if (out.state() == NavigationExecutionController.State.RUNNING && !out.releaseInput()) {
            input.setYaw(player, out.yawDegrees());
            input.apply(out.forward(), out.sideways(), out.jump());
        } else {
            input.release();
            // PAUSED: the caller may revalidate and resume; other terminal states end here.
            if (out.state() != NavigationExecutionController.State.PAUSED) {
                // keep state for reporting; input already released
            }
        }
        io.geopath3d.runtime.PerfTrace.record("input_apply", __i0, __ia, __ic);
        // PHASE-36: an AUTOMATIC soft-deviation pause must not stay PAUSED forever. A user pause
        // sets pausedNeedsRevalidate=true before the controller pauses; an auto pause leaves it
        // false and enters the existing bounded recovery from the REAL player state (rest ->
        // replan from the real position, moving -> brake, airborne -> landing continuation).
        if (out.state() == NavigationExecutionController.State.PAUSED
                && !pausedNeedsRevalidate
                && recoveryService != null
                && !manual
                && player != null) {
            pausedNeedsRevalidate = true;
            beginRecovery(player, currentWorld, "paused for revalidation: " + out.note());
            return isRecovering();
        }
        // PHASE-23: a valid invalidation (STALE) with an unchanged world starts a recovery
        // episode. A world/dimension change or manual takeover never recovers.
        if (out.state() == NavigationExecutionController.State.STALE
                && recoveryService != null
                && currentWorld == world
                && !manual
                && player != null) {
            beginRecovery(player, currentWorld, out.note());
        } else if (out.state() == NavigationExecutionController.State.STALE) {
            lastStaleSkippedRecoveryReason = (recoveryService == null ? "no-recovery-service " : "")
                    + (manual ? "manual-takeover" : "") + " playerNull=" + (player == null);
        }
        return controller.isActive() || isRecovering();
    }

    private void beginRecovery(ClientPlayerEntity player, ClientWorld currentWorld, String reason) {
        io.geopath3d.action.MotionParameters motion;
        try {
            motion = MinecraftMotionParameters.fromPlayer(player, currentWorld);
        } catch (RuntimeException e) {
            recoveryFailureCount++;
        lastRecoveryFailure = ReplanFailureReason.PLAYER_STATE_UNSTABLE;
            lastRecoveryFailureDetail = "motion parameters unavailable: " + e;
            lastStatus = "recovery failed: " + lastRecoveryFailureDetail;
            input.release();
            return;
        }
        if (motion == null) {
            recoveryFailureCount++;
        lastRecoveryFailure = ReplanFailureReason.PLAYER_STATE_UNSTABLE;
            lastRecoveryFailureDetail = "motion parameters unavailable";
            lastStatus = "recovery failed: " + lastRecoveryFailureDetail;
            input.release();
            return;
        }
        recovery = new FabricRuntimeRecovery(recoveryService, 3, 1);
        firstRecoveryTickMsValue = -1;
        // take control back for the recovery episode: braking/airborne continuation applies
        // its own zero/recorded input through the normal injected input path (manual keys are
        // still detected by pollManualTakeover)
        input.begin(player);
        io.geopath3d.action.Action inFlight = controller.currentAction();
        int actionTick = controller.actionTick();
        // PHASE-24: even when invalidating while airborne we pass the real in-flight action and
        // the action's CURRENT tick index, never a fake grounded action.
        recovery.setDynamicBridge(() -> lastEntityRevision, () -> lastObservations);
        // PHASE-33: recovery absolute tick supplier must use the global TickClock (execution ticks do not advance during recovery).
        recovery.setNowTickSupplier(io.geopath3d.runtime.TickClock::current);
        recovery.begin(source, currentWorld, dimension, requestId, handle() == null ? null : handle().path().goal(),
                motion, inFlight, actionTick, input, reason == null ? "path invalidated" : reason);
        recoveryStartTick = System.nanoTime();
        lastRecoveryTotalTicks = 0;
        recoveryEpisodes++;
        lastRecoveryFailure = null;
        lastRecoveryFailureDetail = "";
        lastStatus = "invalidated: " + reason;
    }

    private boolean tickRecovery(ClientPlayerEntity player, ClientWorld currentWorld) {
        long __r0 = io.geopath3d.runtime.PerfTrace.begin();
        long __ra = io.geopath3d.runtime.PerfTrace.allocNow();
        long __rc = io.geopath3d.runtime.PerfTrace.cpuNow();
        try { return tickRecoveryInternal(player, currentWorld); }
        finally { io.geopath3d.runtime.PerfTrace.record("recovery_tick", __r0, __ra, __rc); }
    }

    private boolean tickRecoveryInternal(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (player == null || currentWorld == null || currentWorld != world) {
            if (recovery != null) recovery.abort("world gone or changed");
            recovery = null;
            recoveryFailureCount++;
        lastRecoveryFailure = ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION;
            lastRecoveryFailureDetail = "world gone or changed";
            input.release();
            return false;
        }
        long t0 = System.nanoTime();
        RecoverySession.Output out = recovery.tick(player, currentWorld, input);
        lastRecoveryTotalTicks = System.nanoTime() - t0;
        if (firstRecoveryTickMsValue < 0) firstRecoveryTickMsValue = lastRecoveryTotalTicks / 1_000_000;
        if (recoveryEpisodes > 0 && lastRecoveryFirstTickNanos == 0 || lastRecoveryTotalTicks > maxRecoveryFirstTickNanos) {
            maxRecoveryFirstTickNanos = Math.max(maxRecoveryFirstTickNanos, lastRecoveryTotalTicks);
        }
        lastStatus = recovery.note();
        lastRecoveryEnvelopeVersion = source.environmentVersion();
        lastRecoveryChunkLifecycle = source.chunkLifecycleVersion((int) Math.floor(player.getX()),
                (int) Math.floor(player.getZ()));
        if (out.state() == RecoveryState.RUNNING && out.readyPath() != null) {
            // safe commit: the new path replaces the old execution from the REAL rest state.
            // Clear the recovery episode first so the release below does not record the normal
            // handover as a recovery abort/failure.
            FabricRuntimeRecovery committed = recovery;
            lastRecoveryTrace = committed.trace();
            recovery = null;
            try {
                release();
                boolean started = start(player, out.readyPath(), requestId, source,
                        out.version(), out.coverage(), out.revision(),
                        out.timedPath(), out.dynamicRevision());
                if (!started) {
                    recoveryFailureCount++;
        lastRecoveryFailure = ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION;
                    lastRecoveryFailureDetail = "start rejected: " + lastStatus;
                    lastStatus = "recovery commit rejected: " + lastStatus;
                    return false;
                }
                lastRecoveryGeneration = out.generation();
                recoveryResumes++;
                lastStatus = "recovered generation " + out.generation();
                return true;
            } catch (RuntimeException e) {
                recoveryFailureCount++;
        lastRecoveryFailure = ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION;
                lastRecoveryFailureDetail = "start failed: " + e;
                lastStatus = "recovery commit failed: " + e;
                recovery = null;
                input.release();
                return false;
            }
        }
        if (out.state() == RecoveryState.FAILED || out.state() == RecoveryState.REPLAN_FAILED) {
            lastRecoveryTrace = recovery.trace();
            lastRecoveryFailure = recovery.failure();
            recoveryFailureCount++;
            lastRecoveryFailureDetail = recovery.failureDetail();
            lastStatus = "recovery failed: " + lastRecoveryFailure + " " + lastRecoveryFailureDetail;
            recovery = null;
            input.release();
            return false;
        }
        if (out.state() == RecoveryState.AIRBORNE_RECOVERY && !out.releaseInput()) {
            // continuing the already validated landing trajectory: apply the recorded control
            // with the trajectory's own yaw (recomputed from the control so turning inputs match
            // the simulated trajectory)
            float yaw = out.yawDegrees();
            input.setYaw(player, yaw);
            input.apply(out.forward(), out.sideways(), out.jump());
        } else if (out.state() == RecoveryState.BRAKING || out.state() == RecoveryState.PLANNING
                || out.state() == RecoveryState.SNAPSHOT_REFRESH || out.state() == RecoveryState.INVALIDATED
                || out.state() == RecoveryState.READY_TO_RESUME || out.releaseInput()) {
            // no old-path input; keep injected input at zero during braking / snapshot / planning
            // so manual keyboard never leaks back in, while manual takeover is still polled above.
            input.apply(0, 0, false);
        }
        return recovery != null && recovery.isRecovering();
    }

    /** Client thread: pause and release input. Also stops an active recovery episode. */
    public void pause() {
        if (recovery != null) {
            recovery.abort("paused by user");
            recovery = null;
            input.release();
            if (controller.isActive())
                controller.abort(NavigationExecutionController.State.STOPPED, "paused during recovery");
            pausedNeedsRevalidate = false;
            lastStatus = "paused";
            return;
        }
        if (controller.state() == NavigationExecutionController.State.RUNNING) {
            controller.pause();
            input.release();
            pausedNeedsRevalidate = true;
            lastStatus = "paused";
        }
    }

    /** Client thread: revalidates against the live region version and resumes if still valid. */
    public boolean resume(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (controller.state() != NavigationExecutionController.State.PAUSED) return false;
        if (player == null || currentWorld == null || currentWorld != world) {
            abort(NavigationExecutionController.State.STALE, "world changed before resume");
            return false;
        }
        RegionVersion live = livePathVersion();
        boolean covOk = coverage.covers(FabricPlayerStateAdapter.capture(player).box());
        try {
            controller.resume(live, covOk);
        } catch (RuntimeException e) {
            lastStatus = "resume rejected: " + e.getMessage();
            return false;
        }
        if (controller.state() == NavigationExecutionController.State.RUNNING) {
            input.begin(player);
            pausedNeedsRevalidate = false;
            lastStatus = "resumed";
            return true;
        }
        lastStatus = controller.note();
        return false;
    }

    public void abort(NavigationExecutionController.State target, String note) {
        if (recovery != null) {
            recovery.abort(note == null ? "aborted" : note);
            recovery = null;
        }
        controller.abort(target, note);
        input.release();
        lastStatus = note;
    }

    public void stop() {
        if (recovery != null) { recovery.abort("stopped"); recovery = null; }
        if (controller.state() != NavigationExecutionController.State.IDLE) {
            controller.stop();
        }
        input.release();
        lastStatus = "stopped";
    }

    /** Must be called on world change / disconnect / death: releases input immediately. */
    /** PHASE-24: real client disconnect/disconnect-request: release input, abort recovery and bump epoch. */
    public void onDisconnect(String reason) {
        cachedLiveVersion = null;
        cachedLiveEnv = Long.MIN_VALUE;
        SESSION_EPOCH.incrementAndGet();
        epochDisconnected = true;
        if (recovery != null) { recovery.onDisconnect(reason); recovery = null; }
        input.release();
        if (controller.state() != NavigationExecutionController.State.IDLE)
            controller.abort(NavigationExecutionController.State.STALE, reason);
        lastStatus = "disconnected: " + reason;
        lastRecoveryFailureDetail = reason;
    }

    public long lastRecoveryTickNanos() { return lastRecoveryTotalTicks; }
    private long firstRecoveryTickMsValue = -1;
    public long firstRecoveryTickMsValue() { return firstRecoveryTickMsValue; }
    public long maxRecoveryTickNanos() { return maxRecoveryFirstTickNanos; }

    public void release() {
        cachedLiveVersion = null;
        cachedLiveEnv = Long.MIN_VALUE;
        plannedTimedPath = null;
        plannedDynamicRevision = -1;
        executionStartTick = -1;
        if (recovery != null) {
            recovery.abort("released");
            lastRecoveryFailure = recovery.failure();
            recoveryFailureCount++;
            lastRecoveryFailureDetail = recovery.failureDetail();
            recovery = null;
        }
        input.release();
        if (controller.isActive()) controller.abort(NavigationExecutionController.State.STALE, "released");
    }

    public PlayerInputAdapter inputAdapter() { return input; }
    private NavigationExecutionController.ExecutionHandle handle() { return controller.handle(); }
    public long requestId() { return requestId; }
    public boolean pausedNeedsRevalidate() { return pausedNeedsRevalidate; }

    /**
     * Version token scoped to the chunks the path actually touches (not the whole request).
     * Captured from the LIVE source (chunk load state + current chunk version) at this tick.
     */
    private long cachedLiveEnv = Long.MIN_VALUE;
    private RegionVersion cachedLiveVersion;

    private RegionVersion livePathVersion() {
        long env = source.environmentVersion();
        RegionVersion cached = cachedLiveVersion;
        if (cached != null && cachedLiveEnv == env && cached.worldToken() == world
                && dimension.equals(cached.dimension())) return cached;
        RegionVersion live = RegionVersion.captureForChunks(source, world, dimension, pathChunks);
        cachedLiveEnv = env;
        cachedLiveVersion = live;
        return live;
    }

    /**
     * Compare the live path-scoped token with the start token and return a human-readable diff
     * for diagnostics (chunk key, state/version before -> after), or null when they match.
     */
    public String liveDiff() {
        RegionVersion live = livePathVersion();
        if (startVersion.matches(live)) return null;
        StringBuilder sb = new StringBuilder();
        for (var e : startVersion.chunks().entrySet()) {
            var a = e.getValue();
            var b = live.chunks().get(e.getKey());
            if (b == null) { sb.append(e.getKey()).append(":missing "); continue; }
            if (a.state() != b.state() || a.version() != b.version() || a.lifecycle() != b.lifecycle())
                sb.append(e.getKey()).append(":").append(a.state()).append("/").append(a.version())
                        .append("->").append(b.state()).append("/").append(b.version()).append(" ");
        }
        return sb.toString();
    }

    /** Chunks intersecting the path polyline expanded by the player half-width + margin. */
    private static java.util.Set<ChunkKey> pathChunks(Path path, RegionVersion base) {
        java.util.Set<ChunkKey> keys = new java.util.LinkedHashSet<>();
        java.util.List<Vector3> pts = new java.util.ArrayList<>(path.waypoints());
        // PHASE-21: cover the full per-tick action trajectories (jump/fall arcs), not only the
        // waypoint polyline, so an unrelated change under the arc still stales the execution.
        for (io.geopath3d.path.PathSegment seg : path.segments()) {
            if (seg.hasAction()) pts.addAll(seg.action().trajectory().positions());
        }
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            int x0 = (int) Math.floor(Math.min(a.x(), b.x()) - 1.0);
            int x1 = (int) Math.floor(Math.max(a.x(), b.x()) + 1.0);
            int z0 = (int) Math.floor(Math.min(a.z(), b.z()) - 1.0);
            int z1 = (int) Math.floor(Math.max(a.z(), b.z()) + 1.0);
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) keys.add(new ChunkKey(cx, cz));
        }
        // Keep only chunks the snapshot actually covered (a path must never rely on unknown ones).
        java.util.Set<ChunkKey> known = new java.util.LinkedHashSet<>();
        for (ChunkKey k : keys) if (base.chunks().containsKey(k)) known.add(k);
        return known;
    }

    /** Front collision check using the live world and the real player ShapeContext. */
    private boolean isFrontBlocked(ClientPlayerEntity player, ClientWorld w) {
        float yawRad = (float) Math.toRadians(player.getYaw());
        double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
        double step = 0.55; // player half-width + margin
        var box = player.getBoundingBox();
        double x = player.getX() + fx * step, z = player.getZ() + fz * step;
        var probe = box.offset(fx * step, 0, fz * step);
        // sample a few points in front: feet and head
        for (double y : new double[]{player.getY() + 0.1, player.getY() + 0.9, player.getY() + 1.6}) {
            BlockPos pos = new BlockPos((int) Math.floor(x), (int) Math.floor(y), (int) Math.floor(z));
            if (!w.isChunkLoaded(pos.getX() >> 4, pos.getZ() >> 4)) return true; // unknown is a risk
            var state = w.getBlockState(pos);
            var shape = state.getCollisionShape(w, pos, net.minecraft.block.ShapeContext.of(player));
            if (!shape.isEmpty()) {
                // PHASE-21: real collision sub-shapes, never the block's enclosing box.
                // getBoundingBox() of a stair/slab/fence would report a false block.
                if (intersectsAnySubBox(shape, pos, probe)) return true;
            }
        }
        return false;
    }
    /** True when any real collision sub-box of {@code shape} (offset by pos) intersects probe. */
    private static boolean intersectsAnySubBox(net.minecraft.util.shape.VoxelShape shape,
                                               BlockPos pos, net.minecraft.util.math.Box probe) {
        final boolean[] hit = {false};
        shape.forEachBox((minX, minY, minZ, maxX, maxY, maxZ) -> {
            var sub = new net.minecraft.util.math.Box(minX, minY, minZ, maxX, maxY, maxZ).offset(pos);
            if (sub.intersects(probe)) hit[0] = true;
        });
        return hit[0];
    }

    /**
     * Ground support check: a collision surface just below the player's feet.
     * PHASE-20: uses the real per-block collision shapes and the core SupportModel (sub-boxes
     * only), never the enclosing bounding box of a compound shape.
     */
    private boolean hasGroundSupport(ClientPlayerEntity player, ClientWorld w) {
        if (source == null || w != source.world()) return false;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) return false;
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        return io.geopath3d.runtime.LocalSupportQuery.isSupported(source, ps);
    }
}
