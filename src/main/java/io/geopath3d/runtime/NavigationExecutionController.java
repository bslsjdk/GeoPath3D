package io.geopath3d.runtime;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-19: Minecraft-free path execution controller.
 *
 * It converts a validated {@link Path} into per-tick movement intent (forward/sideways + yaw)
 * and tracks the REAL player state: actual displacement, waypoint arrival, deviation, stuck,
 * world/version invalidation. It never touches a game world, never modifies player coordinates
 * and never presses keys itself; the Fabric adapter applies the intent through the normal
 * Minecraft input path and reports the observed player state back every tick.
 *
 * State machine (invalid transitions are rejected, never silently coerced):
 *   IDLE  -> READY              start(path)
 *   READY -> RUNNING            first tick while still valid
 *   READY -> STALE/STOPPED/FAILED
 *   RUNNING -> PAUSED           deviation / possible path impact / player state issue
 *   RUNNING -> ARRIVED          last waypoint reached with real displacement
 *   RUNNING -> STALE            world/dimension/region version/coverage invalid
 *   RUNNING -> FAILED           stuck / blocked / no progress
 *   RUNNING -> STOPPED          stop() or manual takeover
 *   PAUSED  -> RUNNING          resume() after revalidation
 *   PAUSED  -> STALE/FAILED/STOPPED
 *   ARRIVED/STALE/FAILED/STOPPED -> READY only via start(newPath)
 *
 * Every non-RUNNING state emits zero movement input (release). The caller must also release
 * its own input state when state != RUNNING.
 */
public final class NavigationExecutionController {
    public enum State { IDLE, READY, RUNNING, PAUSED, ARRIVED, STALE, FAILED, STOPPED }

    /** Immutable description of what the path was planned against. */
    public record ExecutionHandle(long requestId, Path path, Object worldToken, String dimension,
                                  RegionVersion regionVersion, ChunkCoverage coverage) {
        public ExecutionHandle {
            if (path == null || path.waypoints().size() < 2) throw new IllegalArgumentException("path with >=2 waypoints required");
            if (worldToken == null || dimension == null) throw new IllegalArgumentException("world token and dimension required");
            if (regionVersion == null || coverage == null) throw new IllegalArgumentException("region version and coverage required");
        }
    }

    /**
     * Per-tick observations from the adapter (client thread).
     *
     * PHASE-19 section 7: {@code changes}/{@code changeTrackingComplete} let the controller
     * distinguish a block change that actually affects the path corridor from unrelated world
     * churn (chunk loads elsewhere, blocks edited away from the path). When change tracking is
     * unavailable, any path-chunk version change is conservative STALE.
     */
    public record Input(PlayerState player, Object worldToken, String dimension,
                        RegionVersion regionVersion, boolean frontBlocked, boolean supported,
                        boolean coverageValid, boolean manualTakeover, long nowNanos,
                        java.util.List<WorldStateSource.BlockChange> changes,
                        boolean changeTrackingComplete,
                        WorldStateSource.ChangeRange changeRange,
                        double velocityX, double velocityY, double velocityZ) {
        /** Compatibility constructor: no measured velocity (treated as unknown/zero). */
        public Input(PlayerState player, Object worldToken, String dimension,
                     RegionVersion regionVersion, boolean frontBlocked, boolean supported,
                     boolean coverageValid, boolean manualTakeover, long nowNanos,
                     java.util.List<WorldStateSource.BlockChange> changes,
                     boolean changeTrackingComplete,
                     WorldStateSource.ChangeRange changeRange) {
            this(player, worldToken, dimension, regionVersion, frontBlocked, supported,
                    coverageValid, manualTakeover, nowNanos, changes, changeTrackingComplete, changeRange,
                    0, 0, 0);
        }
        /** PHASE-21: real player velocity for action-phase feedback. */
        public Input withVelocity(double vx, double vy, double vz) {
            return new Input(player, worldToken, dimension, regionVersion, frontBlocked, supported,
                    coverageValid, manualTakeover, nowNanos, changes, changeTrackingComplete, changeRange,
                    vx, vy, vz);
        }
        public Input(PlayerState player, Object worldToken, String dimension,
                     RegionVersion regionVersion, boolean frontBlocked, boolean supported,
                     boolean coverageValid, boolean manualTakeover, long nowNanos) {
            this(player, worldToken, dimension, regionVersion, frontBlocked, supported,
                    coverageValid, manualTakeover, nowNanos, null, false, null);
        }
        /** PHASE-19 compatibility: a plain change list with an explicit completeness flag. */
        public Input(PlayerState player, Object worldToken, String dimension,
                     RegionVersion regionVersion, boolean frontBlocked, boolean supported,
                     boolean coverageValid, boolean manualTakeover, long nowNanos,
                     java.util.List<WorldStateSource.BlockChange> changes,
                     boolean changeTrackingComplete) {
            this(player, worldToken, dimension, regionVersion, frontBlocked, supported,
                    coverageValid, manualTakeover, nowNanos, changes, changeTrackingComplete, null);
        }
    }

    /** Action execution phase exposed to the input adapter. */
    public enum ActionPhase { NONE, PREP, JUMP_WINDOW, ASCENDING, DESCENDING, LANDING }

    /** Per-tick movement intent. When state != RUNNING, forward/sideways are 0. */
    public record Output(State state, double forward, double sideways, float yawDegrees,
                         Vector3 waypoint, int waypointIndex, boolean releaseInput, String note,
                         boolean jump, ActionPhase actionPhase, String actionKind,
                         boolean sprint, boolean sneak) {
        /** PHASE-19/20 compatibility constructor (no action). */
        public Output(State state, double forward, double sideways, float yawDegrees,
                      Vector3 waypoint, int waypointIndex, boolean releaseInput, String note) {
            this(state, forward, sideways, yawDegrees, waypoint, waypointIndex, releaseInput, note,
                    false, ActionPhase.NONE, null, false, false);
        }
        /** Pre-PHASE-40 compatibility constructor (action without sprint/sneak flags). */
        public Output(State state, double forward, double sideways, float yawDegrees,
                      Vector3 waypoint, int waypointIndex, boolean releaseInput, String note,
                      boolean jump, ActionPhase actionPhase, String actionKind) {
            this(state, forward, sideways, yawDegrees, waypoint, waypointIndex, releaseInput, note,
                    jump, actionPhase, actionKind, false, false);
        }
    }

    // Tunable control parameters (measured defaults; see docs/PHASE19-REPORT.md).
    private double waypointRadius = 0.35;      // horizontal arrival radius for intermediate waypoints
    private double arrivalRadius = 0.30;       // horizontal radius for the final goal
    private double verticalTolerance = 0.75;   // |player.y - waypoint.y| allowed at a waypoint
    private double maxDeviation = 1.0;         // distance from path polyline before pausing
    private double hardDeviation = 2.0;        // distance that cannot be recovered by short correction
    private int offPathPauseTicks = 6;         // consecutive off-path ticks before pausing
    private int offPathFailTicks = 40;         // consecutive off-path ticks before failing
    private int stuckTicks = 40;               // consecutive ticks without progress before failing
    private double minProgressPerWindow = 0.05; // blocks moved in progressWindowTicks to count as progress
    private int progressWindowTicks = 10;
    private float maxTurnRateDegreesPerTick = 30f;
    private double slowdownRadius = 1.0;       // start slowing down near the current waypoint
    private double corridorMargin = 0.9;       // horizontal margin around the path that matters
    private double verticalMargin = 2.5;       // vertical margin around the path that matters

    private State state = State.IDLE;
    private ExecutionHandle handle;
    private int waypointIndex;                  // index of the waypoint being approached (>=1)
    private double lastForward, lastSideways;
    private float yaw = Float.NaN;
    private PlayerState lastPlayer;
    private int offPathTicks, stuckCounter, ticksSinceProgress;
    // PHASE-21: action execution state for the current segment
    private int segmentIndex;
    private io.geopath3d.action.Action currentAction;
    private int actionTick;
    private boolean actionJumpIssued, actionLeftGround, actionLandingChecked;
    private int actionFailTicks;
    private int actionRestWaitTicks;
    private boolean actionJumpEnabled = true;
    /** Ticks after the jump input is emitted that the real player may take to leave the ground. */
    private int jumpLaunchWindowTicks = 3;
    private static final int ACTION_DEVIATION_FAIL_TICKS = 12;
    private static final int ACTION_OVERRUN_TICKS = 20;
    private static final double ACTION_DEVIATION_TOLERANCE = 0.9;
    // A segment starts where the previous one ended, but the player may be up to the end
    // tolerance away and keeps moving for one more tick before the next segment begins, so the
    // start check must allow that much slack. More than a block away is genuinely lost.
    private static final double ACTION_START_TOLERANCE = 1.0;
    private static final class ActionKindName { static final String WAIT = "WAIT"; }
    private static final double ACTION_END_TOLERANCE = 0.5;
    private double progressAnchorX, progressAnchorZ;
    private String lastNote = "";

    public State state() { return state; }
    /** PHASE-23: the action currently being executed (null outside action segments). */
    public io.geopath3d.action.Action currentAction() { return currentAction; }
    public int actionTick() { return actionTick; }
    /**
     * Ticks the real player may take to leave the ground after the jump input was emitted.
     * Default 3; adapters behind an IPC bridge with occasional one/two-tick jitter may raise it
     * (1..40). A jump that never launches still fails safely and releases input.
     */
    public void setJumpLaunchWindowTicks(int ticks) {
        if (ticks < 1 || ticks > 40) throw new IllegalArgumentException("jumpLaunchWindowTicks must be in 1..40");
        this.jumpLaunchWindowTicks = ticks;
    }
    public int jumpLaunchWindowTicks() { return jumpLaunchWindowTicks; }
    public String note() { return lastNote; }
    public ExecutionHandle handle() { return handle; }
    public int currentWaypointIndex() { return waypointIndex; }
    public Vector3 currentWaypoint() {
        if (handle == null) return null;
        List<Vector3> pts = handle.path().waypoints();
        return waypointIndex < pts.size() ? pts.get(waypointIndex) : pts.get(pts.size() - 1);
    }
    public boolean isActive() { return state == State.RUNNING || state == State.READY || state == State.PAUSED; }

    public void setTuning(double waypointRadius, double arrivalRadius, double verticalTolerance,
                          double maxDeviation, double hardDeviation) {
        if (!(waypointRadius > 0) || !(arrivalRadius > 0) || !(verticalTolerance > 0)
                || !(maxDeviation > 0) || !(hardDeviation >= maxDeviation))
            throw new IllegalArgumentException("invalid tuning");
        this.waypointRadius = waypointRadius; this.arrivalRadius = arrivalRadius;
        this.verticalTolerance = verticalTolerance; this.maxDeviation = maxDeviation; this.hardDeviation = hardDeviation;
    }

    /** Starts a new execution. Only allowed from IDLE, READY, ARRIVED, STALE, FAILED or STOPPED. */
    public void start(ExecutionHandle newHandle) {
        if (newHandle == null) throw new IllegalArgumentException("handle required");
        if (state == State.RUNNING || state == State.PAUSED)
            throw new IllegalStateException("cannot start while " + state + "; stop first");
        if (newHandle.path().validationStatus() != Path.ValidationStatus.VALID)
            throw new IllegalArgumentException("path is not validated");
        if (!newHandle.regionVersion().reliable())
            throw new IllegalArgumentException("cannot execute with unreliable region version");
        handle = newHandle;
        waypointIndex = 1;
        lastForward = 0; lastSideways = 0;
        yaw = Float.NaN;
        offPathTicks = 0; stuckCounter = 0; ticksSinceProgress = 0;
        lastPlayer = null;
        progressAnchorX = Double.NaN; progressAnchorZ = Double.NaN;
        segmentIndex = 0;
        currentAction = null;
        actionTick = 0;
        actionJumpIssued = false; actionLeftGround = false; actionLandingChecked = false;
        actionFailTicks = 0;
        actionRestWaitTicks = 0;
        state = State.READY;
        lastNote = "ready";
    }

    public void pause() {
        if (state != State.RUNNING) throw new IllegalStateException("pause only allowed from RUNNING, was " + state);
        state = State.PAUSED; lastForward = 0; lastSideways = 0; lastNote = "paused";
    }

    /** Resumes a paused execution; the caller must have revalidated the path first. */
    public void resume(RegionVersion currentVersion, boolean stillCovered) {
        if (state != State.PAUSED) throw new IllegalStateException("resume only allowed from PAUSED, was " + state);
        if (currentVersion == null || !handle.regionVersion().matches(currentVersion)) {
            fail(State.STALE, "revalidation: region version changed");
            return;
        }
        if (!stillCovered) { fail(State.STALE, "revalidation: coverage invalid"); return; }
        offPathTicks = 0; stuckCounter = 0; ticksSinceProgress = 0;
        progressAnchorX = Double.NaN; progressAnchorZ = Double.NaN;
        state = State.RUNNING; lastNote = "resumed";
    }

    public void stop() {
        if (state == State.IDLE) return;
        state = State.STOPPED; lastForward = 0; lastSideways = 0; lastNote = "stopped";
    }

    /** Marks the execution failed/stale from outside (e.g. manual takeover, path invalid). */
    public void abort(State target, String note) {
        if (target != State.FAILED && target != State.STALE && target != State.STOPPED)
            throw new IllegalArgumentException("abort target must be FAILED, STALE or STOPPED");
        if (!isActive()) return;
        fail(target, note);
    }

    private void fail(State target, String note) {
        state = target; lastForward = 0; lastSideways = 0; lastNote = note;
    }

    /**
     * Runs one control tick from the observed REAL player state and live world facts.
     * Must be called every client tick while active.
     */
    public Output tick(Input in) {
        if (in == null || in.player() == null) throw new IllegalArgumentException("input with player required");
        if (state == State.IDLE || state == State.ARRIVED || state == State.FAILED
                || state == State.STALE || state == State.STOPPED)
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);

        PlayerState p = in.player();
        // ---- world/version gate (highest priority) ----
        if (!handle.worldToken().equals(in.worldToken())) {
            fail(State.STALE, "world changed");
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        if (!handle.dimension().equals(in.dimension())) {
            fail(State.STALE, "dimension changed");
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        if (in.regionVersion() == null) {
            fail(State.STALE, "region version unavailable");
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        if (!handle.regionVersion().matches(in.regionVersion())) {
            // Path-scoped version differs: decide spatially whether it affects this path.
            // PHASE-20: the change information must cover the WHOLE range (last accepted
            // baseline, live version]; an explicit range that does not match those versions or
            // is marked incomplete is conservative and stales.
            java.util.List<WorldStateSource.BlockChange> changes = in.changes();
            boolean complete = in.changeTrackingComplete();
            WorldStateSource.ChangeRange range = in.changeRange();
            if (range != null) {
                long baseVersion = handle.regionVersion().environmentVersion();
                long liveVersion = in.regionVersion().environmentVersion();
                if (!range.complete()
                        || range.fromVersion() != baseVersion
                        || range.toVersion() != liveVersion
                        || range.changes() == null) {
                    fail(State.STALE, "change range does not cover the live version gap: "
                            + range.fromVersion() + "->" + range.toVersion()
                            + " expected " + baseVersion + "->" + liveVersion
                            + (range.note().isEmpty() ? "" : " (" + range.note() + ")"));
                    return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
                }
                changes = range.changes();
                complete = true;
            }
            boolean noChange = complete && changes.isEmpty()
                    && range != null && range.complete()
                    && range.fromVersion() == handle.regionVersion().environmentVersion()
                    && range.toVersion() == in.regionVersion().environmentVersion()
                    && handle.regionVersion().matches(in.regionVersion());
            if (!noChange) {
                var decision = PathVersionGate.evaluate(handle.regionVersion(), in.regionVersion(),
                        changes, complete,
                        corridorPointsCached(handle.path()), corridorMargin, verticalMargin);
                if (decision.stale()) {
                    fail(State.STALE, decision.reason());
                    return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
                }
                // Unrelated change: adopt the new baseline so we do not re-evaluate it every tick.
                if (!handle.regionVersion().equals(in.regionVersion()))
                    handle = new ExecutionHandle(handle.requestId(), handle.path(), handle.worldToken(),
                            handle.dimension(), in.regionVersion(), handle.coverage());
            }
        }
        if (!in.coverageValid()) {
            fail(State.STALE, "coverage invalid");
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        boolean actionPath = hasActions();
        if (!p.groundNavigationEligible()) {
            // PHASE-21: an in-flight jump/fall action is legitimately airborne; other motion
            // environments (water, lava, flying, swimming, vehicles) are still rejected.
            // The action trajectory itself says whether leaving the ground is expected: JUMP/FALL
            // always, STEP_UP on its first tick (vanilla sets onGround=false before the step
            // resolves), STEP_DOWN when walking off an edge. Real physics lags the action clock by
            // a tick, so allow airborne whenever the current action's validated trajectory has
            // any airborne sample; water/lava/flying/swimming/vehicles stay rejected.
            boolean actionAirborne = false;
            if (currentAction != null) {
                for (io.geopath3d.action.ActionTrajectory.Sample smp : currentAction.trajectory().samples())
                    if (!smp.onGround()) { actionAirborne = true; break; }
            }
            boolean allowedAirborne = actionPath && currentAction != null && actionAirborne
                    && !p.inWater() && !p.inLava() && !p.flying() && !p.swimming() && !p.passenger();
            if (!allowedAirborne) {
                fail(State.FAILED, "player state not eligible for ground navigation");
                return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
            }
        }
        if (in.manualTakeover()) {
            fail(State.STOPPED, "manual takeover");
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        if (state == State.PAUSED) {
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        if (state == State.READY) state = State.RUNNING;
        if (actionPath) return tickAction(in, p);

        // ---- actual displacement feedback ----
        double dx = 0, dz = 0;
        if (lastPlayer != null) {
            dx = p.x() - lastPlayer.x();
            dz = p.z() - lastPlayer.z();
        }
        double moved = Math.hypot(dx, dz);

        List<Vector3> pts = handle.path().waypoints();
        Vector3 wp = pts.get(waypointIndex);
        double distWp = Math.hypot(wp.x() - p.x(), wp.z() - p.z());
        double distY = Math.abs(wp.y() - p.y());

        // ---- waypoint arrival (box/ground/support aware, hysteresis) ----
        boolean last = waypointIndex == pts.size() - 1;
        double radius = last ? arrivalRadius : waypointRadius;
        if (distWp <= radius && distY <= verticalTolerance && p.onGround() && in.supported()) {
            if (last) {
                state = State.ARRIVED;
                lastForward = 0; lastSideways = 0; lastNote = "arrived at goal";
                lastPlayer = p;
                return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
            }
            waypointIndex++;
            offPathTicks = 0; stuckCounter = 0; ticksSinceProgress = 0;
            progressAnchorX = Double.NaN; progressAnchorZ = Double.NaN;
            wp = pts.get(waypointIndex);
            distWp = Math.hypot(wp.x() - p.x(), wp.z() - p.z());
        }

        // ---- deviation from the planned polyline ----
        double deviation = distanceToPolyline(pts, p.x(), p.y(), p.z());
        if (deviation > maxDeviation) {
            offPathTicks++;
            if (deviation > hardDeviation || offPathTicks >= offPathFailTicks) {
                fail(State.FAILED, "off path beyond recovery: deviation=" + round(deviation));
                return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
            }
            if (offPathTicks >= offPathPauseTicks) {
                pause();
                lastNote = "off path; paused for revalidation: deviation=" + round(deviation);
                return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
            }
        } else {
            offPathTicks = 0;
        }

        // ---- front collision / support ----
        if (in.frontBlocked()) {
            fail(State.FAILED, "front blocked");
            return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
        }
        if (!in.supported()) {
            fail(State.FAILED, "lost ground support");
            return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
        }

        // ---- progress / stuck detection based on ACTUAL displacement ----
        if (Double.isNaN(progressAnchorX)) { progressAnchorX = p.x(); progressAnchorZ = p.z(); ticksSinceProgress = 0; }
        ticksSinceProgress++;
        if (ticksSinceProgress >= progressWindowTicks) {
            double advanced = Math.hypot(p.x() - progressAnchorX, p.z() - progressAnchorZ);
            progressAnchorX = p.x(); progressAnchorZ = p.z(); ticksSinceProgress = 0;
            if (advanced < minProgressPerWindow) {
                stuckCounter += progressWindowTicks;
                if (stuckCounter >= stuckTicks) {
                    fail(State.FAILED, "no progress (stuck)");
                    return new Output(state, 0, 0, yaw, wp, waypointIndex, true, lastNote);
                }
            } else {
                stuckCounter = 0;
            }
        }

        // ---- steering: yaw towards the waypoint, forward speed with slowdown near it ----
        float desiredYaw = (float) Math.toDegrees(Math.atan2(-(wp.x() - p.x()), wp.z() - p.z()));
        if (Float.isNaN(yaw)) yaw = desiredYaw;
        else yaw = approachAngle(yaw, desiredYaw, maxTurnRateDegreesPerTick);
        double forward = 1.0;
        if (distWp < slowdownRadius) forward = Math.max(0.2, distWp / slowdownRadius);
        lastForward = forward; lastSideways = 0;
        lastNote = "running";
        lastPlayer = p;
        return new Output(state, forward, 0, yaw, wp, waypointIndex, false, lastNote);
    }

    private boolean hasActions() {
        if (handle == null) return false;
        if (handle.path() == cachedCorridorPath && cachedHasActions != null) return cachedHasActions;
        boolean any = false;
        for (PathSegment s : handle.path().segments()) if (s.hasAction()) { any = true; break; }
        cachedHasActions = any;
        return any;
    }

    /**
     * PHASE-21: executes one action segment per tick. The controller never moves the player:
     * it emits the same input the action was generated with (yaw, forward, a single jump tick
     * in the jump window) and observes the REAL player position/velocity/onGround to confirm
     * the jump launch, the flight and the landing. Drift beyond tolerance or a missed jump
     * window fails safely; the caller releases all input on every non-RUNNING state.
     */
    private Output tickAction(Input in, PlayerState p) {
        List<PathSegment> segs = handle.path().segments();
        if (segmentIndex >= segs.size()) {
            state = State.ARRIVED; lastForward = 0; lastSideways = 0; lastNote = "arrived at goal";
            lastPlayer = p;
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote);
        }
        PathSegment seg = segs.get(segmentIndex);
        io.geopath3d.action.Action action = seg.action();
        if (action == null) { fail(State.FAILED, "segment " + segmentIndex + " has no action"); return out(); }
        if (action != currentAction) { currentAction = action; actionTick = 0; actionJumpIssued = false;
            actionLeftGround = false; actionLandingChecked = false; actionFailTicks = 0;
            actionRestWaitTicks = 0; }
        // PHASE-36: resolve the action yaw BEFORE any early PREP/FAILED return. The old code only
        // assigned yaw after the rest-wait branch, so a "waiting for rest" output carried yaw=NaN
        // (start() initialises yaw to NaN) and the adapter wrote NaN into the player's view,
        // permanently disabling the manual view-change check.
        float actionYaw = parseFloat(action.params().get("yaw"), Float.isNaN(yaw) ? 0f : yaw);
        yaw = actionYaw;

        Vector3 end = action.end();
        Vector3 start = action.start();
        double distStart = Math.hypot(start.x() - p.x(), start.z() - p.z());
        double dyStart = Math.abs(start.y() - p.y());
        if (actionTick == 0 && (distStart > ACTION_START_TOLERANCE || dyStart > 0.5)) {
            fail(State.FAILED, "action start mismatch: dist=" + round(distStart) + " dy=" + round(dyStart));
            return out();
        }
        // PHASE-22: every action is a real rest-to-rest macro. Before issuing the first control
        // of a new action the real player must actually be at rest on the ground (residual
        // horizontal speed clamped, |v|<0.003); otherwise the next action would be executed
        // from a different velocity than the one it was simulated with. No input is issued
        // while waiting (the previous action's braking tail is zeros), bounded by ACTION_OVERRUN_TICKS.
        boolean atRest = p.onGround()
                && Math.abs(in.velocityX()) < 0.003 && Math.abs(in.velocityZ()) < 0.003;
        if (actionTick == 0 && !atRest) {
            // A brand-new execution must start from a real rest state: the path was planned from
            // the recorded start position with zero horizontal velocity. A moving player can
            // never be treated as that rest start (that would silently shift the whole
            // trajectory); the caller must brake safely and replan from the real rest state.
            if (segmentIndex == 0) {
                fail(State.FAILED, "player is moving at path start: vx=" + round(in.velocityX())
                        + " vz=" + round(in.velocityZ()) + " (PLAYER_STATE_UNSTABLE)");
                return out();
            }
            actionRestWaitTicks++;
            if (actionRestWaitTicks > ACTION_OVERRUN_TICKS) {
                fail(State.FAILED, "action start never reached rest: vx=" + round(in.velocityX())
                        + " vz=" + round(in.velocityZ()));
                return out();
            }
            lastForward = 0; lastSideways = 0; lastPlayer = p;
            lastNote = "waiting for rest before action " + action.kind();
            return new Output(state, 0, 0, yaw, end, waypointIndex, false, lastNote,
                    false, ActionPhase.PREP, action.kind().name());
        }
        if (actionTick == 0) actionRestWaitTicks = 0;
        double distEnd = Math.hypot(end.x() - p.x(), end.z() - p.z());
        double dyEnd = Math.abs(end.y() - p.y());
        // PHASE-22: an action is complete only after ALL its per-tick controls have been issued
        // (actionTick >= action.ticks()). Its braking tail (reverse input) is part of the action;
        // declaring arrival early on the position tolerance would drop that tail and leave the
        // real player short of the action's rest end, breaking the next action's start state.
        boolean controlsIssued = actionTick >= action.ticks();
        if (controlsIssued && p.onGround() && distEnd <= ACTION_END_TOLERANCE && dyEnd <= 0.35 && in.supported()) {
            segmentIndex++;
            waypointIndex = segmentIndex + 1;
            currentAction = null;
            actionTick = 0;
            lastPlayer = p;
            if (segmentIndex >= segs.size()) {
                state = State.ARRIVED; lastForward = 0; lastSideways = 0; lastNote = "arrived at goal";
                return out();
            }
            lastNote = "action " + segs.get(segmentIndex).action().kind() + " ready";
            return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, false, lastNote,
                    false, ActionPhase.PREP, segs.get(segmentIndex).action().kind().name());
        }

        // PHASE-27: WAIT contract. A WAIT macro must be executed with zero controls at a REAL
        // grounded rest position; no air wait, no support loss, no position teleport. The full
        // wait duration must elapse before the next action starts.
        if (action.kind() == io.geopath3d.action.ActionKind.WAIT) {
            if (!p.onGround()) {
                fail(State.FAILED, "WAIT requires ground: player is airborne");
                return out();
            }
            if (!in.supported()) {
                fail(State.FAILED, "WAIT lost ground support");
                return out();
            }
            double drift = Math.hypot(p.x() - action.start().x(), p.z() - action.start().z());
            if (drift > 0.05 || Math.abs(p.y() - action.start().y()) > 0.25) {
                fail(State.FAILED, "WAIT position changed: drift=" + round(drift));
                return out();
            }
            if (actionTick >= action.ticks()) {
                // full wait duration elapsed: move to the next action (revalidated next tick)
                segmentIndex++;
                waypointIndex = segmentIndex + 1;
                currentAction = null;
                actionTick = 0;
                lastPlayer = p;
                if (segmentIndex >= segs.size()) {
                    state = State.ARRIVED; lastForward = 0; lastSideways = 0; lastNote = "arrived at goal";
                    return out();
                }
                lastNote = "wait complete; action " + segs.get(segmentIndex).action().kind() + " ready";
                return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, false, lastNote,
                        false, ActionPhase.PREP, segs.get(segmentIndex).action().kind().name());
            }
            actionTick++;
            lastForward = 0; lastSideways = 0;
            lastPlayer = p;
            lastNote = "waiting " + actionTick + "/" + action.ticks();
            return new Output(state, 0, 0, yaw, end, waypointIndex, false, lastNote,
                    false, ActionPhase.PREP, ActionKindName.WAIT);
        }
        double forward = parseDouble(action.params().get("forward"), 1.0);
        // PHASE-22: the per-tick control recorded in the validated trajectory is authoritative
        // (forward/sideways/jumping), so execution applies the exact same input sequence the
        // action was simulated with. Tick 0 is the start sample; actionTick counts issued ticks.
        double sideways = 0.0;
        boolean sampleJump = false;
        // Controller tick k emits the input that transitions action sample k -> k+1, so it uses
        // sample[k+1].control() (sample[0] is the start state and carries no input). Past the end
        // of the trajectory no input is applied while waiting for arrival (never a stale default).
        forward = 0.0;
        io.geopath3d.action.ActionTrajectory.Sample controlSample = null;
        int nextSample = actionTick + 1;
        if (nextSample >= 0 && nextSample < action.trajectory().samples().size())
            controlSample = action.trajectory().samples().get(nextSample);
        if (controlSample != null) {
            forward = controlSample.control().forward();
            sideways = controlSample.control().sideways();
            sampleJump = controlSample.control().jumping();
        }
        // The validated trajectory was produced with exactly this yaw from its first tick. Any
        // gradual turn would move the player off the planned arc (fatal on narrow stairs), so an
        // action segment sets the view yaw directly — the same normal mouse-look steering the
        // earlier path used, just without smoothing.
        boolean jump = false;
        ActionPhase phase = ActionPhase.NONE;
        boolean jumpOrFall = action.kind() == io.geopath3d.action.ActionKind.JUMP
                || action.kind() == io.geopath3d.action.ActionKind.FALL;
        if (sampleJump) {
            jump = true;
            actionJumpIssued = true;
            phase = ActionPhase.JUMP_WINDOW;
        } else if (jumpOrFall) {
            if (!p.onGround()) {
                actionLeftGround = true;
                phase = in.velocityY() > 0.0 ? ActionPhase.ASCENDING : ActionPhase.DESCENDING;
            } else if (actionLeftGround) {
                phase = ActionPhase.LANDING;
            } else {
                phase = actionJumpIssued ? ActionPhase.JUMP_WINDOW : ActionPhase.PREP;
                if (actionJumpIssued && actionTick > jumpLaunchWindowTicks && !actionLeftGround) {
                    fail(State.FAILED, "jump did not launch within the jump window");
                    return out();
                }
            }
        } else {
            phase = p.y() > end.y() + 0.05 ? ActionPhase.DESCENDING : ActionPhase.NONE;
        }

        // deviation against the validated action trajectory (the flight arc, not a straight line)
        double deviation = distanceToAction(action, p.x(), p.y(), p.z());
        if (deviation > ACTION_DEVIATION_TOLERANCE) {
            actionFailTicks++;
            if (deviation > hardDeviation) {
                // PHASE-34: beyond hardDeviation (2.0) the deviation is unrecoverable -> FAILED.
                fail(State.FAILED, "action trajectory deviation=" + round(deviation));
                return out();
            }
            if (actionFailTicks >= ACTION_DEVIATION_FAIL_TICKS) {
                // PHASE-34: a soft deviation (maxDeviation..hardDeviation) is recoverable: the
                // state-machine contract says RUNNING -> PAUSED on deviation for revalidation,
                // release input and let the caller revalidate/resume. Previously the action
                // trajectory check FAILED every deviation > 0.9 after 12 ticks, which
                // contradicted the polyline contract (deviation 1.0..2.0 pauses, > 2.0 fails)
                // and broke the real-client deviation acceptance (1.6-block push -> FAILED).
                pause();
                lastNote = "action trajectory deviation; paused for revalidation: deviation=" + round(deviation);
                return out();
            }
        } else {
            actionFailTicks = 0;
        }
        if (actionTick > action.ticks() + ACTION_OVERRUN_TICKS) {
            fail(State.FAILED, "action " + action.kind() + " exceeded its trajectory by "
                    + ACTION_OVERRUN_TICKS + " ticks");
            return out();
        }
        actionTick++;
        lastForward = forward; lastSideways = sideways;
        lastPlayer = p;
        lastNote = "action " + action.kind() + " tick " + actionTick + "/" + action.ticks();
        String modeParam = action.params().get("mode");
        boolean sprint = "SPRINT".equals(modeParam);
        boolean sneak = "SNEAK".equals(modeParam);
        return new Output(state, forward, sideways, yaw, end, waypointIndex, false, lastNote,
                jump, phase, action.kind().name(), sprint, sneak);
    }

    private Output out() {
        return new Output(state, 0, 0, yaw, currentWaypoint(), waypointIndex, true, lastNote,
                false, ActionPhase.NONE, currentAction == null ? null : currentAction.kind().name());
    }

    private static float parseFloat(String s, float fallback) {
        if (s == null) return fallback;
        try { return Float.parseFloat(s); } catch (NumberFormatException e) { return fallback; }
    }

    private static double parseDouble(String s, double fallback) {
        if (s == null) return fallback;
        try { return Double.parseDouble(s); } catch (NumberFormatException e) { return fallback; }
    }

    /**
     * PHASE-36: points used for the world-change corridor gate. Action segments are checked
     * against their FULL per-tick trajectory (jump arcs, step paths), not only the waypoint
     * endpoints; a block placed under a jump arc must stale the execution before old input is
     * applied again.
     */
    private Path cachedCorridorPath;
    private List<Vector3> cachedCorridor;
    private Boolean cachedHasActions;

    private List<Vector3> corridorPointsCached(Path path) {
        if (path == cachedCorridorPath && cachedCorridor != null) return cachedCorridor;
        cachedCorridor = corridorPoints(path);
        cachedCorridorPath = path;
        return cachedCorridor;
    }

    private static List<Vector3> corridorPoints(Path path) {
        List<Vector3> pts = new ArrayList<>(path.waypoints());
        for (PathSegment seg : path.segments()) {
            if (seg.hasAction()) pts.addAll(seg.action().trajectory().positions());
        }
        return pts;
    }

    private static double distanceToAction(io.geopath3d.action.Action action, double x, double y, double z) {
        List<io.geopath3d.action.ActionTrajectory.Sample> smp = action.trajectory().samples();
        double best = Double.MAX_VALUE;
        for (int i = 0; i + 1 < smp.size(); i++) {
            Vector3 a = smp.get(i).position(), b = smp.get(i + 1).position();
            double abx = b.x() - a.x(), abz = b.z() - a.z();
            double len2 = abx * abx + abz * abz;
            double t = len2 == 0 ? 0 : ((x - a.x()) * abx + (z - a.z()) * abz) / len2;
            t = Math.max(0, Math.min(1, t));
            double px = a.x() + abx * t, pz = a.z() + abz * t;
            double py = a.y() + (b.y() - a.y()) * t;
            double dx = x - px, dy = y - py, dz = z - pz;
            double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d < best) best = d;
        }
        return best;
    }

    private static float approachAngle(float current, float target, float maxStep) {
        float delta = target - current;
        while (delta > 180f) delta -= 360f;
        while (delta < -180f) delta += 360f;
        if (Math.abs(delta) <= maxStep) return target;
        return current + Math.signum(delta) * maxStep;
    }

    private static double distanceToPolyline(List<Vector3> pts, double x, double y, double z) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            double abx = b.x() - a.x(), abz = b.z() - a.z();
            double len2 = abx * abx + abz * abz;
            double t = len2 == 0 ? 0 : ((x - a.x()) * abx + (z - a.z()) * abz) / len2;
            t = Math.max(0, Math.min(1, t));
            double px = a.x() + abx * t, pz = a.z() + abz * t;
            double py = a.y() + (b.y() - a.y()) * t;
            double d = Math.sqrt((x - px) * (x - px) + (y - py) * (y - py) + (z - pz) * (z - pz));
            if (d < best) best = d;
        }
        return best;
    }

    private static double round(double v) { return Math.round(v * 1000.0) / 1000.0; }
}
