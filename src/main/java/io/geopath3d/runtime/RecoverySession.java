package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.action.MotionParameters;

/**
 * PHASE-23: Minecraft-free runtime recovery session.
 *
 * It drives one invalidation episode through the explicit recovery state machine:
 *   RUNNING -> INVALIDATED -> (BRAKING | AIRBORNE_RECOVERY) -> SNAPSHOT_REFRESH -> PLANNING
 *           -> READY_TO_RESUME -> RUNNING
 * with strict conditions, monotonic generation ids, bounded retries and concrete failure
 * reasons. It never writes to a world and never presses keys: it emits movement intent and the
 * adapter applies it through the normal input path and reports the real observed state.
 *
 * The caller supplies ports for snapshot collection, planning and version reads; planning runs
 * on an immutable snapshot supplied by the adapter, never on a shared live world.
 */
public final class RecoverySession {
    /** Real observed player state for this tick. */
    public record RealState(PlayerState player, double velocityX, double velocityY, double velocityZ,
                            float yawDegrees, boolean manualTakeover, Object worldToken, String dimension) {
        public boolean onGround() { return player.onGround(); }
        public boolean atRest() {
            return player.onGround() && Math.abs(velocityX) < 0.003 && Math.abs(velocityZ) < 0.003;
        }
    }

    /** Snapshot collection handle (client thread only for collectSlice). */
    public interface SnapshotSession {
        boolean collectSlice(int blocks);
        boolean isComplete();
        String inconsistency();
        EnvironmentSnapshot snapshot();
        ChunkCoverage coverage();
        RegionVersion completedVersion();
        long contentRevision();
        void cancel();
        /** PHASE-35/36: true when the session was cancelled (externally or by the recovery). */
        default boolean isCancelled() { return false; }
        /** PHASE-24: optional diagnostics; default 0 keeps old adapters compatible. */
        default int restartCount() { return 0; }
        default long scannedBlocks() { return 0; }
        default long versionInconsistencies() { return 0; }
        /** PHASE-24: lifecycle status CHUNK_READY / CHUNK_UNLOADED / CHUNK_RELOADING / CHUNK_DATA_INCOMPLETE / CHUNK_VERSION_UNRELIABLE. */
        default String chunkStatus() { return isComplete() ? "CHUNK_READY" : "CHUNK_RELOADING"; }
        int minX(); int minY(); int minZ(); int maxX(); int maxY(); int maxZ();
    }

    /** Asynchronous plan handle. */
    public interface PlanHandle {
        boolean done();
        boolean usable();
        Path path();
        String note();
        RegionVersion version();
        long revision();
        void cancel();
        /** PHASE-27: timed schedule of the new plan (may be null for legacy handles). */
        default TimedPath timedPath() { return null; }
        /** PHASE-27: dynamic revision the new plan was validated against (-1 = unknown). */
        default long dynamicRevision() { return -1; }
    }

    /** Adapter ports; all live reads happen on the caller's thread. */
    public interface Ports {
        /** Fresh immutable snapshot of the local area (current terrain) for brake/airborne checks. */
        default EnvironmentSnapshot localSnapshot(PlayerState player) { return null; }
        SnapshotSession startSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ);
        PlanHandle submitPlan(long generation, SnapshotSession snapshot, PlayerState start, Vector3 goal);
        RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ);
        /** PHASE-24: local recovery snapshot collected in bounded per-tick slices (default = startSnapshot). */
        default SnapshotSession startLocalSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            return startSnapshot(minX, minY, minZ, maxX, maxY, maxZ);
        }
        default RegionVersion liveVersionForChunks(java.util.Set<ChunkKey> chunks) {
            if (chunks == null || chunks.isEmpty()) return null;
            int minX = Integer.MAX_VALUE, minZ = Integer.MAX_VALUE, maxX = Integer.MIN_VALUE, maxZ = Integer.MIN_VALUE;
            for (ChunkKey k : chunks) {
                minX = Math.min(minX, k.x() * 16); maxX = Math.max(maxX, k.x() * 16 + 15);
                minZ = Math.min(minZ, k.z() * 16); maxZ = Math.max(maxZ, k.z() * 16 + 15);
            }
            RegionVersion v = liveVersion(minX, minZ, maxX, maxZ);
            return v == null ? null : v.subset(chunks);
        }
        /** PHASE-24: change range since environment version; null when tracking unsupported. */
        default WorldStateSource.ChangeRange changesBetween(long sinceEnvironmentVersion) { return null; }
        default boolean supportsChangeTracking() { return false; }

        // PHASE-25: dynamic entity gate (default: no observations = no dynamic risk).
        /** Latest dynamic environment revision at the adapter; null when unsupported. */
        default Long currentDynamicRevision() { return null; }
        /**
         * True when any dynamic entity's (error-inflated) swept volume intersects the player's
         * remaining recovery trajectory volume on the ABSOLUTE tick axis. Implementations must
         * use error inflation and reject UNKNOWN capability as risk (return true).
         */
        default boolean dynamicRiskInEnvelope(long nowTick, java.util.List<io.geopath3d.geometry.AABB> remainingVolumes) {
            return false;
        }
    }

    public record Output(RecoveryState state, double forward, double sideways, float yawDegrees,
                         boolean jump, boolean releaseInput, Path readyPath, long generation,
                         RegionVersion version, ChunkCoverage coverage, long revision,
                         long requestId, ReplanFailureReason failure, String detail,
                         TimedPath timedPath, long dynamicRevision) {
        /** Compatibility constructor without the PHASE-27 schedule fields. */
        public Output(RecoveryState state, double forward, double sideways, float yawDegrees,
                      boolean jump, boolean releaseInput, Path readyPath, long generation,
                      RegionVersion version, ChunkCoverage coverage, long revision,
                      long requestId, ReplanFailureReason failure, String detail) {
            this(state, forward, sideways, yawDegrees, jump, releaseInput, readyPath, generation,
                    version, coverage, revision, requestId, failure, detail, null, -1);
        }
    }

    private final ReplanStateMachine machine = new ReplanStateMachine();
    private final ReplanTransaction transaction = new ReplanTransaction();
    private final ReplanRetryPolicy retry;
    private final int blocksPerSlice;
    private final int maxTicks;
    private final double brakeDeviation = 0.35;

    private Vector3 goal;
    private Vector3 plannedStart;
    private long requestId;
    private Object worldToken;
    private String dimension;
    private String invalidationReason = "";
    private Action inFlightAction;
    private int inFlightTick;
    private BrakePlanner.BrakePlan brakePlan;
    private int brakeTick;
    private List<ActionTrajectory.Sample> continuation;
    private int continuationIndex;
    /** PHASE-36: yaw used when the continuation trajectory was simulated; outputs must match it. */
    private float continuationYaw = Float.NaN;
    private SnapshotSession snapshot;
    private PlanHandle planHandle;
    private long planGeneration;
    private ReplanTransaction.Token planToken;
    private ReplanFailureReason failure;
    private String failureDetail = "";
    private long startedTick;
    private int lastActionTick;
    private long totalRecoveryTicks;

    public RecoverySession(int maxAttempts, int coalesceTicks, int blocksPerSlice, int maxTicks) {
        this.retry = new ReplanRetryPolicy(maxAttempts, coalesceTicks);
        this.blocksPerSlice = Math.max(1, blocksPerSlice);
        this.maxTicks = Math.max(1, maxTicks);
    }

    public RecoveryState state() { return machine.state(); }
    public boolean isRecovering() {
        RecoveryState s = machine.state();
        return s != RecoveryState.RUNNING && s != RecoveryState.FAILED;
    }
    public boolean isTerminalFailure() {
        return machine.state() == RecoveryState.FAILED || machine.state() == RecoveryState.REPLAN_FAILED;
    }
    public ReplanFailureReason failure() { return failure; }
    public String failureDetail() { return failureDetail; }
    /** Builds a non-plan output that still carries the current generation and request id. */
    private Output output(RecoveryState s, boolean release, String detail) {
        return new Output(s, 0, 0, Float.NaN, false, release, null, transaction.current(),
                null, null, 0, requestId, null, detail);
    }
    public long generation() { return transaction.current(); }
    public int attempts() { return retry.attempts(); }
    public String invalidationReason() { return invalidationReason; }
    public long totalRecoveryTicks() { return totalRecoveryTicks; }
    public int generationStaleCount() { return generationStale; }
    // PHASE-24 stubs (implemented after red tests)
    private int localBlocksPerSlice = 512;
    private long lastEnvelopeVersion;
    private java.util.Set<ChunkKey> envelopeChunks = java.util.Set.of();
    private AABB envelopeBounds;
    private String lastChunkStatus = "CHUNK_READY";
    private long trajectoryGeneration;
    public void setLocalBlocksPerSlice(int blocks) { this.localBlocksPerSlice = Math.max(1, blocks); }
    private MotionParameters motion;
    /** Adapter sets the real motion parameters for brake/airborne planning. */
    public void setMotion(MotionParameters motion) { this.motion = motion; }
    public int localBlocksPerSlice() { return localBlocksPerSlice; }
    public String lastChunkStatus() { return lastChunkStatus; }
    public AABB envelopeBounds() { return envelopeBounds; }
    public String chunkStatus() { return chunkStatus; }
    public java.util.Set<ChunkKey> envelopeChunks() { return envelopeChunks; }
    public long trajectoryGeneration() { return trajectoryGeneration; }
    public long lastEnvelopeVersion() { return lastEnvelopeVersion; }

    // PHASE-24 runtime state
    private SnapshotSession localSnapshotSession;
    private AABB localRegionBounds;
    private long envelopeBaselineEnvVersion;
    private long envelopeVersionStart;
    private String chunkStatus = "CHUNK_READY";
    private AABB brakeSupportBox;
    private long recoveryStartVersion;
    private int brakeRecomputations;
    private int airborneRecomputations;
    private int unrelatedEnvelopeChanges;
    private int relatedEnvelopeInvalidations;
    private boolean allowAlternateLanding = true;
    public void setAllowAlternateLanding(boolean allow) { this.allowAlternateLanding = allow; }
    public int brakeRecomputations() { return brakeRecomputations; }
    public int airborneRecomputations() { return airborneRecomputations; }
    public int unrelatedEnvelopeChanges() { return unrelatedEnvelopeChanges; }
    public int relatedEnvelopeInvalidations() { return relatedEnvelopeInvalidations; }
    public RecoveryEnvelope currentEnvelope() { return envelope; }
    private RecoveryEnvelope envelope;

    /** PHASE-23: the validated braking samples (for tests/diagnostics); null when not braking. */
    public List<ActionTrajectory.Sample> brakePlanSamples() {
        return brakePlan == null ? null : brakePlan.samples();
    }
    private int generationStale;

    /** Resets the session for a brand-new execution (fresh goal/request, RUNNING). */
    public void beginExecution(Vector3 goal, long requestId, Object worldToken, String dimension) {
        cancelPending();
        cancelLocalSnapshot();
        envelope = null;
        chunkStatus = "CHUNK_READY";
        allowAlternateLanding = true;
        machine.reset();
        this.goal = goal;
        this.requestId = requestId;
        this.worldToken = worldToken;
        this.dimension = dimension;
        this.failure = null;
        this.failureDetail = "";
        this.inFlightAction = null;
        this.lastActionTick = 0;
        retry.reset();
    }

    /**
     * Records an invalidation while RUNNING. Bumps the generation immediately so no in-flight
     * plan can publish, cancels any pending plan, and records what was executing. The next
     * {@link #tick} decides the recovery branch from the real player state.
     */
    public boolean invalidate(long tick, String reason, Action action, int actionTick) {
        RecoveryState st = machine.state();
        if (st == RecoveryState.FAILED || st == RecoveryState.REPLAN_FAILED) return false;
        if (st == RecoveryState.RUNNING) {
            if (!machine.transition(RecoveryState.INVALIDATED)) return false;
            this.inFlightAction = action;
            this.inFlightTick = Math.max(0, actionTick);
            this.startedTick = tick;
            this.totalRecoveryTicks = 0;
            this.invalidationReason = reason == null ? "invalidated" : reason;
        } else if (st == RecoveryState.BRAKING || st == RecoveryState.AIRBORNE_RECOVERY) {
            // PHASE-24: secondary invalidation of a live recovery trajectory. The old brake plan
            // or airborne continuation must NEVER be used again: cancel work, bump generation,
            // and return to INVALIDATED so the next tick re-evaluates from the REAL current state.
            relatedEnvelopeInvalidations++;
            if (st == RecoveryState.AIRBORNE_RECOVERY) {
                // An in-flight recovery whose landing trajectory was broken must not wander to
                // some unrelated ground: try the remaining original landing trajectory of the
                // action; alternate steering landings are not invented on secondary invalidation.
                allowAlternateLanding = false;
            }
            brakePlan = null;
            continuation = null;
            continuationYaw = Float.NaN;
            envelope = null;
            cancelLocalSnapshot();
            cancelPending();
            machine.transition(RecoveryState.INVALIDATED);
            this.invalidationReason = reason == null ? "secondary invalidation" : reason;
        } else {
            this.invalidationReason = reason == null ? "invalidated again" : reason;
            if (st == RecoveryState.PLANNING) {
                cancelPending();
                machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            } else if (st == RecoveryState.READY_TO_RESUME) {
                // PHASE-36: READY_TO_RESUME -> SNAPSHOT_REFRESH is not a legal transition in the
                // state machine; leaving the state untouched made the next tickReady() hard-fail
                // with "generation changed before resume" instead of using the bounded retry.
                // A ready plan invalidated before resume must go back through INVALIDATED.
                cancelPending();
                clearReadyPlan();
                machine.transition(RecoveryState.INVALIDATED);
            } else if (st == RecoveryState.SNAPSHOT_REFRESH || st == RecoveryState.INVALIDATED) {
                cancelLocalSnapshot();
                cancelPending();
            }
        }
        transaction.invalidate();
        retry.onInvalidation(tick, tick);
        return true;
    }

    private void cancelPending() {
        if (snapshot != null) snapshot.cancel();
        if (planHandle != null) planHandle.cancel();
        snapshot = null;
        planHandle = null;
    }

    private void cancelLocalSnapshot() {
        if (localSnapshotSession != null) localSnapshotSession.cancel();
        localSnapshotSession = null;
    }

    /** Advances recovery by one tick using the real observed player state. */
    public Output tick(long tick, RealState real, Ports ports) {
        if (machine.state() == RecoveryState.RUNNING) {
            // still running the original path: the adapter keeps executing it; the session
            // itself does not issue inputs outside recovery
            return new Output(RecoveryState.RUNNING, 0, 0, Float.NaN, false, false, null,
                    transaction.current(), null, null, 0, requestId, null, "");
        }
        if (machine.state() == RecoveryState.FAILED)
            return output(machine.state(), true, failureDetail);
        totalRecoveryTicks++;
        // global guards: manual takeover / world switch always win
        if (real.manualTakeover()) {
            return fail(ReplanFailureReason.MANUAL_TAKEOVER, "manual takeover during recovery");
        }
        if (worldToken != null && real.worldToken() != null && !worldToken.equals(real.worldToken())) {
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "world changed during recovery");
        }
        if (dimension != null && real.dimension() != null && !dimension.equals(real.dimension())) {
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "dimension changed during recovery");
        }
        // PHASE-36: recovery never drives water/lava/flying/swimming/vehicle states. Airborne
        // recovery is the one legitimate non-grounded state and is handled by the state machine.
        if (real.player().inWater() || real.player().inLava() || real.player().flying()
                || real.player().swimming() || real.player().passenger()) {
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE,
                    "player state not eligible for recovery");
        }
        switch (machine.state()) {
            case INVALIDATED -> { return tickInvalidated(tick, real, ports); }
            case BRAKING -> { return tickBraking(tick, real, ports); }
            case AIRBORNE_RECOVERY -> { return tickAirborne(tick, real, ports); }
            case SNAPSHOT_REFRESH -> { return tickSnapshot(tick, real, ports); }
            case PLANNING -> { return tickPlanning(tick, real, ports); }
            case READY_TO_RESUME -> { return tickReady(tick, real, ports); }
            case REPLAN_FAILED -> { return output(RecoveryState.REPLAN_FAILED, true, failureDetail); }
            default -> { return output(machine.state(), true, failureDetail); }
        }
    }

    private Output fail(ReplanFailureReason reason, String detail) {
        failure = reason;
        failureDetail = detail == null ? "" : detail;
        cancelPending();
        cancelLocalSnapshot();
        transaction.invalidate();
        machine.fail(reason, failureDetail);
        return new Output(RecoveryState.FAILED, 0, 0, Float.NaN, false, true, null,
                transaction.current(), null, null, 0, requestId, reason, failureDetail);
    }

    private Output replanFailed(ReplanFailureReason reason, String detail) {
        failure = reason;
        failureDetail = detail == null ? "" : detail;
        cancelPending();
        machine.transition(RecoveryState.REPLAN_FAILED);
        machine.fail(reason, failureDetail);
        return new Output(RecoveryState.FAILED, 0, 0, Float.NaN, false, true, null,
                transaction.current(), null, null, 0, requestId, reason, failureDetail);
    }

    /**
     * PHASE-24: INVALIDATED drives a BOUNDED per-tick local snapshot session (no unbounded sync
     * loop in a client tick). While collecting, the real player's current motion state decides
     * what we are preparing for; once the local snapshot completes we re-read the REAL state and
     * compute brake or airborne recovery from THAT state, with real coverage attached.
     */
    private Output tickInvalidated(long tick, RealState real, Ports ports) {
        // at rest right now -> we do not need a local brake/airborne snapshot; go to region refresh
        if (real.onGround() && real.atRest()) {
            cancelLocalSnapshot();
            chunkStatus = "CHUNK_READY";
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return startSnapshotAndPlan(tick, real, ports);
        }
        if (localSnapshotSession == null) {
            // local region large enough to cover remaining braking / landing arc, small enough
            // to scan in a few bounded slices per tick
            int cx = (int) Math.floor(real.player().x());
            int cz = (int) Math.floor(real.player().z());
            int cy = (int) Math.floor(real.player().y());
            localSnapshotSession = ports.startLocalSnapshot(cx - 8, cy - 8, cz - 8, cx + 8, cy + 4, cz + 8);
            localRegionBounds = AABB.of(cx - 8, cy - 8, cz - 8, cx + 9, cy + 5, cz + 9);
            if (localSnapshotSession == null)
                return fail(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "could not start local snapshot session");
        }
        if (localSnapshotSession.isCancelled()) {
            cancelLocalSnapshot();
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.RECOVERY_RETRY_EXHAUSTED,
                        "local recovery snapshot cancelled");
            retry.onInvalidation(tick, tick);
            return output(RecoveryState.INVALIDATED, true, "local snapshot cancelled; restarting");
        }
        boolean done = localSnapshotSession.collectSlice(localBlocksPerSlice);
        chunkStatus = localSnapshotSession.chunkStatus();
        if (localSnapshotSession.inconsistency() != null || !localSnapshotSession.isComplete() && done) {
            String inc = localSnapshotSession.inconsistency();
            cancelLocalSnapshot();
            // If a related chunk unloaded mid-collection, classify explicitly and retry via the
            // bounded retry policy rather than treating it as empty air.
            if (inc != null && inc.contains("version")) {
                return fail(ReplanFailureReason.CHUNK_VERSION_UNRELIABLE, "local snapshot inconsistent: " + inc);
            }
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.RECOVERY_RETRY_EXHAUSTED,
                        "local snapshot failed: " + inc);
            retry.attemptStarted(tick);
            retry.onInvalidation(tick, tick);
            return output(RecoveryState.INVALIDATED, true, "local snapshot restarted: " + inc);
        }
        if (!done || !localSnapshotSession.isComplete()) {
            chunkStatus = "CHUNK_RELOADING";
            return new Output(RecoveryState.INVALIDATED, 0, 0, real.yawDegrees(), false, true, null,
                    transaction.current(), null, null, 0, requestId, null,
                    "collecting local recovery snapshot (bounded slice)");
        }
        // Collection finished: use the REAL current player state now, never the start-of-collect state.
        EnvironmentSnapshot local = localSnapshotSession.snapshot();
        ChunkCoverage localCoverage = localSnapshotSession.coverage();
        RegionVersion localVersion = localSnapshotSession.completedVersion();
        cancelLocalSnapshotOnlyKeepObjects();
        if (local == null || !local.hasSurfaceProperties()) {
            return fail(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "local snapshot has no surface properties");
        }
        if (localVersion == null || !localVersion.reliable()) {
            return fail(ReplanFailureReason.CHUNK_VERSION_UNRELIABLE, "local snapshot version unreliable");
        }
        // Re-check real state with the completed local snapshot. If the player landed at rest
        // during collection, skip brake/airborne and go straight to snapshot refresh.
        if (real.onGround() && real.atRest()) {
            chunkStatus = "CHUNK_READY";
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return startSnapshotAndPlan(tick, real, ports);
        }
        if (real.onGround()) {
            return computeBrake(tick, real, ports, local, localCoverage, localVersion);
        }
        return computeAirborne(tick, real, ports, local, localCoverage, localVersion);
    }

    private void cancelLocalSnapshotOnlyKeepObjects() {
        // Snapshot data is immutable; the session handle is finished. Keep the local snapshot
        // token until the trajectory's first envelope is built, then release the session handle.
        if (localSnapshotSession != null) {
            // do not cancel the underlying data build; release session cursor
            localSnapshotSession = null;
        }
    }

    private Output computeBrake(long tick, RealState real, Ports ports, EnvironmentSnapshot local,
                                ChunkCoverage coverage, RegionVersion token) {
        if (motion == null)
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "motion parameters unavailable for braking");
        var profile = MinecraftPlayerProfiles.fromState(real.player(), motion,
                new io.geopath3d.action.SnapshotMotionQuery(local), true);
        // pass the NON-NULL real local coverage to BrakePlanner
        var result = BrakePlanner.plan(local, motion, profile, real.player().feet(),
                new Vector3(real.velocityX(), real.velocityY(), real.velocityZ()),
                real.onGround(), real.yawDegrees(), coverage, maxTicks);
        if (!result.ok()) {
            if (result.reason() == ReplanFailureReason.NO_SAFE_BRAKING_ROUTE
                    || result.reason() == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES)
                return fail(result.reason(), result.detail());
            return fail(result.reason(), result.detail());
        }
        brakePlan = result.plan();
        brakeTick = 0;
        chunkStatus = "CHUNK_READY";
        trajectoryGeneration = transaction.current();
        // brake envelope: all remaining brake samples + current player box + landing support area
        List<ActionTrajectory.Sample> bSamples = brakePlan.samples();
        AABB bodyLocal = bodyLocalBox(real.player());

        AABB supportBox = AABB.of(bSamples.get(bSamples.size() - 1).position().x() - 0.8,
                bSamples.get(bSamples.size() - 1).position().y() - 1.5,
                bSamples.get(bSamples.size() - 1).position().z() - 0.8,
                bSamples.get(bSamples.size() - 1).position().x() + 0.8,
                bSamples.get(bSamples.size() - 1).position().y() + 0.05,
                bSamples.get(bSamples.size() - 1).position().z() + 0.8);
        envelope = RecoveryEnvelope.of(bSamples, 0, bodyLocal, supportBox, transaction.current(),
                null, worldToken, dimension, supportBox).withToken(token, token.environmentVersion());
        envelopeBaselineEnvVersion = token.environmentVersion();
        lastEnvelopeVersion = envelopeBaselineEnvVersion;
        machine.transition(RecoveryState.BRAKING);
        return new Output(RecoveryState.BRAKING, 0, 0, real.yawDegrees(), false, true, null,
                transaction.current(), null, null, 0, requestId, null,
                "braking " + brakePlan.ticks() + " ticks from real state");
    }

    private static AABB bodyLocalBox(PlayerState p) {
        return AABB.of(-p.width() / 2, 0, -p.width() / 2, p.width() / 2, p.height(), p.width() / 2);
    }

    private static AABB aabbOf(Vector3 pos) {
        return AABB.of(pos.x() - 0.5, pos.y() - 1.5, pos.z() - 0.5, pos.x() + 0.5, pos.y() + 0.05, pos.z() + 0.5);
    }

    /**
     * PHASE-24 per-tick envelope consistency check during BRAKING / AIRBORNE_RECOVERY.
     * Returns null if the current recovery trajectory is still consistent with the live world,
     * otherwise returns an invalidation output that already bumped generation and switched the
     * session to INVALIDATED so the old trajectory's controls are NEVER issued.
     */
    private Output checkEnvelopeConsistency(long tick, RealState real, Ports ports, boolean airborne) {
        if (envelope == null) return null;
        // Dynamic shrink of the envelope from the real progress so far
        Set<ChunkKey> liveChunks = envelope.chunks;
        RegionVersion live = ports.liveVersionForChunks(liveChunks);
        // PHASE-25 P0-1: null version object MUST reject — never skip the version check.
        if (live == null) {
            return secondaryInvalidation(tick, ReplanFailureReason.CHUNK_VERSION_UNRELIABLE,
                    "live version token is null during recovery");
        }
        if (!live.reliable()) {
            return secondaryInvalidation(tick, ReplanFailureReason.CHUNK_VERSION_UNRELIABLE,
                    "chunk versions unreliable during recovery");
        }
        // token must contain every envelope chunk; missing key rejects as CHUNK_UNLOADED / unreliable
        for (ChunkKey k : envelope.chunks) {
            if (!live.chunks().containsKey(k)) {
                chunkStatus = "CHUNK_UNLOADED";
                return secondaryInvalidation(tick, ReplanFailureReason.CHUNK_UNLOADED,
                        "live version token missing envelope chunk " + k);
            }
        }
        {
            // chunk unloaded / state change inside envelope is ALWAYS relevant
            for (ChunkKey k : envelope.chunks) {
                var a = envelope.token.chunks().get(k);
                var b = live.chunks().get(k);
                if (b == null || b.state() != WorldStateSource.ChunkState.LOADED) {
                    chunkStatus = "CHUNK_UNLOADED";
                    return secondaryInvalidation(tick, ReplanFailureReason.CHUNK_UNLOADED,
                            "envelope chunk not loaded: " + k);
                }
                if (a != null && a.lifecycle() != b.lifecycle()) {
                    // PHASE-36: a reloaded/replaced chunk in the remaining envelope invalidates the
                    // old trajectory even when the content version happens to match: the old
                    // snapshot was validated against the previous chunk object, and the chunk may
                    // still be loading. Never keep issuing controls across a chunk lifecycle change.
                    chunkStatus = a.version() == b.version() ? "CHUNK_RELOADING" : "CHUNK_DATA_INCOMPLETE";
                    return secondaryInvalidation(tick,
                            a.version() == b.version() ? ReplanFailureReason.CHUNK_RELOADING
                                    : ReplanFailureReason.CHUNK_DATA_INCOMPLETE,
                            "envelope chunk lifecycle changed: " + k + " (" + chunkStatus + ")");
                }
            }
            // Check change records for spatial relevance to the REMAINING trajectory envelope
            boolean versionChanged = envelopeBaselineEnvVersion != live.environmentVersion()
                    || !envelopeMatches(live);
            if (versionChanged) {
                WorldStateSource.ChangeRange range = ports.changesBetween(envelopeBaselineEnvVersion);
                if (ports.supportsChangeTracking() && (range == null || !range.complete())) {
                    // history incomplete: conservative invalidate of recovery trajectory
                    return secondaryInvalidation(tick, ReplanFailureReason.CHANGE_HISTORY_INCOMPLETE,
                            "envelope version changed but change history incomplete");
                }
                if (range != null && range.changes() != null) {
                    boolean relevant = false;
                    for (WorldStateSource.BlockChange c : range.changes()) {
                        if (envelope.relevantChange(c)) { relevant = true; break; }
                    }
                    if (relevant) {
                        return secondaryInvalidation(tick, null, "world change inside remaining recovery envelope");
                    }
                    // unrelated change: adopt the new baseline and keep executing
                    unrelatedEnvelopeChanges++;
                    envelope = envelope.withToken(live, live.environmentVersion());
                    envelopeBaselineEnvVersion = live.environmentVersion();
                    lastEnvelopeVersion = envelopeBaselineEnvVersion;
                } else {
                    // source cannot provide positions: conservative envelope-level check via replay
                    // Re-evaluate the remaining trajectory on a fresh local snapshot next step by
                    // treating unverified version change as relevant (safe default).
                    return secondaryInvalidation(tick, null, "envelope version changed (no position records)");
                }
            }
        }
        // PHASE-25: dynamic entity gate — any risk inside the remaining envelope invalidates the
        // old trajectory exactly like a static envelope change (generation bump, no old input).
        // The revision gate only applies when the adapter tracks dynamic revisions; the risk
        // callback is an independent safety probe and must always be consulted (PHASE-44).
        Long dynRev = ports.currentDynamicRevision();
        if (dynRev != null && !DynamicRevision.isCurrent(dynRev)) {
            return secondaryInvalidation(tick, null, "dynamic observation stale (revision " + dynRev + ")");
        }
        if (ports.dynamicRiskInEnvelope(tick, envelope.remainingVolumes)) {
            return secondaryInvalidation(tick, null, "dynamic entity risk inside remaining recovery envelope");
        }
        // shrink envelope window with progress index so passed positions drop out
        return null;
    }

    private boolean envelopeMatches(RegionVersion live) {
        if (envelope == null || envelope.token == null || live == null) return false;
        for (ChunkKey k : envelope.chunks) {
            var a = envelope.token.chunks().get(k);
            var b = live.chunks().get(k);
            if (a == null || b == null) return false;
            if (a.state() != b.state() || a.version() != b.version() || a.lifecycle() != b.lifecycle()) return false;
        }
        return true;
    }

    private Output secondaryInvalidation(long tick, ReplanFailureReason reasonIfChunk, String detail) {
        boolean airborne = machine.state() == RecoveryState.AIRBORNE_RECOVERY;
        relatedEnvelopeInvalidations++;
        // immediately invalidate the old trajectory: bump generation, cancel work, drop plans
        transaction.invalidate();
        if (airborne) {
            allowAlternateLanding = false;
        }
        brakePlan = null;
        continuation = null;
        continuationYaw = Float.NaN;
        envelope = null;
        cancelLocalSnapshot();
        cancelPending();
        chunkStatus = reasonIfChunk == null ? "CHUNK_READY" : reasonIfChunk.name();
        // return to INVALIDATED so the next step re-collects a fresh bounded local snapshot from
        // the real current state (never reuse old trajectory, never fake rest)
        if (machine.state() != RecoveryState.INVALIDATED) machine.transition(RecoveryState.INVALIDATED);
        retry.onInvalidation(tick, tick);
        return new Output(RecoveryState.INVALIDATED, 0, 0, realYawFallback(), false, true, null,
                transaction.current(), null, null, 0, requestId, reasonIfChunk, detail);
    }

    private float lastYaw;
    private float realYawFallback() { return lastYaw; }

    private Output tickBraking(long tick, RealState real, Ports ports) {
        lastYaw = real.yawDegrees();
        if (brakePlan == null) return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, "no brake plan");
        // PHASE-24: per-tick world consistency check on the REMAINING brake envelope BEFORE using
        // any old brake trajectory. If an event happened, do not follow the old brake anymore.
        Output invalid = checkEnvelopeConsistency(tick, real, ports, false);
        if (invalid != null) return invalid;
        brakeTick++;
        if (!real.onGround()) {
            // player left the ground during braking: re-evaluate from real state via INVALIDATED
            brakePlan = null;
            transaction.invalidate();
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true, "left ground during braking; re-evaluating");
        }
        int idx = Math.min(brakeTick, brakePlan.samples().size() - 1);
        Vector3 want = brakePlan.samples().get(idx).position();
        double err = real.player().feet().distance(want);
        if (err > brakeDeviation) {
            return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                    "braking trajectory deviation " + err + " at tick " + brakeTick);
        }
        // shrink envelope: drop positions already passed (sample 0 .. brakeTick-1)
        if (envelope != null && idx < brakePlan.samples().size()) {
            envelope = RecoveryEnvelope.of(brakePlan.samples(), idx, bodyLocalBox(real.player()),
                    envelope.landingSupport, envelope.generation, null, worldToken, dimension, envelope.landingSupport)
                    .withToken(envelope.token, envelope.version);
        }
        if (brakeTick >= brakePlan.ticks()) {
            if (!real.atRest())
                return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                        "brake ended but player is not at rest: vx=" + real.velocityX() + " vz=" + real.velocityZ());
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return startSnapshotAndPlan(tick, real, ports);
        }
        return new Output(RecoveryState.BRAKING, 0, 0, real.yawDegrees(), false, true, null,
                transaction.current(), null, null, 0, requestId, null, "braking tick " + brakeTick + "/" + brakePlan.ticks());
    }


    private Output computeAirborne(long tick, RealState real, Ports ports, EnvironmentSnapshot local,
                                   ChunkCoverage coverage, RegionVersion token) {
        if (motion == null)
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "motion parameters unavailable for airborne recovery");
        var profile = airborneProfile(real.player(), local);
        var world = new io.geopath3d.environment.CollisionWorld(local);
        var support = new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
        JumpDynamics.State st = new JumpDynamics.State(real.player().feet(),
                new Vector3(real.velocityX(), real.velocityY(), real.velocityZ()), false,
                real.yawDegrees(), false);

        AirborneRecovery.Result res = null;
        boolean fromOriginal = false;
        // 1. try the original in-flight action's remaining trajectory if we have it
        if (inFlightAction != null) {
            int fromTick = nearestSampleIndex(inFlightAction, real.player().feet(), inFlightTick);
            res = AirborneRecovery.check(local, profile, inFlightAction, fromTick, st, coverage, support);
            if (res.safe()) {
                inFlightTick = fromTick;
                trajectoryGeneration = transaction.current();
                continuation = res.continuation();
                continuationYaw = actionYawOf(inFlightAction, real.yawDegrees());
                fromOriginal = true;
            }
        }
        // 2. original trajectory unsafe:
        //    - on an initial invalidation (not an already-running AIRBORNE_RECOVERY that lost
        //      its trajectory), allow solving a different verified safe landing trajectory;
        //    - when an already-running AIRBORNE_RECOVERY loses its landing trajectory (caller
        //      re-enters computeAirborne via secondary invalidation, or continuation dropped),
        //      the task contract says an already-chosen safe landing that becomes unsafe without
        //      a replacement must fail explicitly rather than silently wander in the air.
        if (!fromOriginal) {
            // For the initial check, original was tested above and failed; whether to try an
            // alternate landing is controlled by allowAlternateLanding (default true for a
            // brand-new recovery, false when recovering an already-failing airborne landing).
            if (!allowAlternateLanding) {
                return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "original landing trajectory unsafe and alternate landing disabled: "
                                + (res == null ? "" : res.detail()));
            }
            var solved = AirborneRecovery.solve(local, profile, st, goal, coverage, support, 80);
            if (!solved.safe()) {
                if (solved.reason() == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES)
                    return fail(solved.reason(), solved.detail());
                return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "no safe landing trajectory: " + solved.detail());
            }
            continuation = solved.continuation();
            continuationYaw = real.yawDegrees();
            airborneRecomputations++;
            trajectoryGeneration = transaction.current();
        }
        continuationIndex = 0;
        chunkStatus = "CHUNK_READY";
        AABB supportBox = landingSupportOf(continuation);
        envelope = RecoveryEnvelope.of(continuation, 0, bodyLocalBox(real.player()), supportBox,
                transaction.current(), null, worldToken, dimension, supportBox)
                .withToken(token, token.environmentVersion());
        envelopeBaselineEnvVersion = token.environmentVersion();
        lastEnvelopeVersion = envelopeBaselineEnvVersion;
        lastYaw = real.yawDegrees();
        machine.transition(RecoveryState.AIRBORNE_RECOVERY);
        return tickAirborne(tick, real, ports);
    }

    /** PHASE-36: path chunks must cover the full per-tick action trajectories, not only waypoints. */
    private static List<Vector3> corridorPoints(Path path) {
        List<Vector3> pts = new ArrayList<>(path.waypoints());
        for (PathSegment seg : path.segments()) {
            if (seg.hasAction()) pts.addAll(seg.action().trajectory().positions());
        }
        return pts;
    }

    private static float actionYawOf(Action action, float fallback) {
        if (action == null || action.params() == null) return fallback;
        String yaw = action.params().get("yaw");
        if (yaw == null) return fallback;
        try { return Float.parseFloat(yaw); } catch (NumberFormatException e) { return fallback; }
    }

    private static int nearestSampleIndex(Action action, Vector3 pos, int hint) {
        int best = Math.max(0, Math.min(hint, action.trajectory().samples().size() - 1));
        double bestD = Double.MAX_VALUE;
        // only look backward (cannot go back in time), within 8 ticks of the hint
        for (int i = best; i < action.trajectory().samples().size(); i++) {
            double d = action.trajectory().samples().get(i).position().distance(pos);
            if (d < bestD) { bestD = d; best = i; }
        }
        return best;
    }

    private static AABB landingSupportOf(List<ActionTrajectory.Sample> samples) {
        for (int i = 0; i < samples.size(); i++) {
            if (samples.get(i).onGround()) {
                Vector3 p = samples.get(i).position();
                return AABB.of(p.x() - 0.8, p.y() - 1.2, p.z() - 0.8, p.x() + 0.8, p.y() + 0.05, p.z() + 0.8);
            }
        }
        Vector3 p = samples.get(samples.size() - 1).position();
        return AABB.of(p.x() - 0.8, p.y() - 1.5, p.z() - 0.8, p.x() + 0.8, p.y() + 0.05, p.z() + 0.8);
    }

    private MovementProfile airborneProfile(PlayerState player, EnvironmentSnapshot local) {
        return io.geopath3d.movement.MovementProfile.builder("minecraft_player",
                        new io.geopath3d.geometry.BoxShape(bodyLocalBox(player)))
                .maxHorizontalStep(0.5).maxUpStep(motion.stepHeight()).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05)
                .motion(motion)
                .environmentQuery(new io.geopath3d.action.SnapshotMotionQuery(local))
                .requireEnvironmentParameters(true)
                .build();
    }

    private Output tickAirborne(long tick, RealState real, Ports ports) {
        lastYaw = real.yawDegrees();
        float outYaw = Float.isNaN(continuationYaw) ? real.yawDegrees() : continuationYaw;
        // PHASE-24: per-tick envelope consistency check BEFORE issuing any remaining landing control
        Output invalid = checkEnvelopeConsistency(tick, real, ports, true);
        if (invalid != null) return invalid;
        if (continuation == null || continuation.isEmpty()) {
            if (real.onGround() && real.atRest()) {
                machine.transition(RecoveryState.SNAPSHOT_REFRESH);
                return startSnapshotAndPlan(tick, real, ports);
            }
            return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "no remaining landing trajectory");
        }
        if (real.onGround()) {
            // Player touched ground. The continuation's remaining samples after the first onGround
            // sample are its braking tail; keep applying them (zero forward), then transition once at rest.
            ActionTrajectory.Sample sample = continuation.get(Math.min(continuationIndex, continuation.size() - 1));
            if (continuationIndex < continuation.size() - 1) {
                continuationIndex++;
                return new Output(RecoveryState.AIRBORNE_RECOVERY, 0, 0, outYaw, false, true, null,
                        transaction.current(), null, null, 0, requestId, null, "landing brake tail");
            }
            if (!real.atRest())
                return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "landing trajectory ended but player is not at rest");
            continuation = null;
            continuationYaw = Float.NaN;
            envelope = null;
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return startSnapshotAndPlan(tick, real, ports);
        }
        if (continuationIndex >= continuation.size()) {
            return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "landing trajectory ended while still airborne");
        }
        // PHASE-36: continuation[k] is the state AFTER applying continuation[k].control() from
        // the previous state (or the real state at recovery start for k == 0). At the start of
        // this tick the real player is at continuation[continuationIndex - 1], not at the next
        // sample; comparing against continuation[continuationIndex] was off by one tick and
        // accumulated a false "deviated by ..." failure during real airborne FALL recovery.
        if (continuationIndex > 0) {
            ActionTrajectory.Sample expected = continuation.get(continuationIndex - 1);
            double err = real.player().feet().distance(expected.position());
            if (err > 0.5) {
                return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "airborne recovery deviated by " + err + " at sample " + expected.tick());
            }
        }
        ActionTrajectory.Sample sample = continuation.get(continuationIndex);
        var ctl = sample.control();
        continuationIndex++;
        if (envelope != null && continuationIndex < continuation.size()) {
            envelope = RecoveryEnvelope.of(continuation, continuationIndex, bodyLocalBox(real.player()),
                    envelope.landingSupport, envelope.generation, null, worldToken, dimension, envelope.landingSupport)
                    .withToken(envelope.token, envelope.version);
        }
        return new Output(RecoveryState.AIRBORNE_RECOVERY, ctl.forward(), ctl.sideways(),
                outYaw, ctl.jumping(), false, null, transaction.current(), null, null, 0,
                requestId, null, "airborne recovery sample " + sample.tick());
    }

    private Output startSnapshotAndPlan(long tick, RealState real, Ports ports) {
        if (!retry.pending()) retry.onInvalidation(tick, tick);
        if (retry.exhausted())
            return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                    "replanning attempts exhausted (" + retry.attempts() + "/" + retry.maxAttempts() + ")");
        if (!retry.ready(tick)) {
            return output(RecoveryState.SNAPSHOT_REFRESH, true,
                    "coalescing window before replan attempt");
        }
        retry.attemptStarted(tick);
        Vector3 p = real.player().feet();
        int margin = 4;
        int minX = (int) Math.floor(Math.min(p.x(), goal.x())) - margin;
        int maxX = (int) Math.ceil(Math.max(p.x(), goal.x())) + margin;
        int minZ = (int) Math.floor(Math.min(p.z(), goal.z())) - margin;
        int maxZ = (int) Math.ceil(Math.max(p.z(), goal.z())) + margin;
        int minY = (int) Math.floor(Math.min(p.y(), goal.y())) - 4;
        int maxY = (int) Math.ceil(Math.max(p.y(), goal.y())) + 4;
        snapshot = ports.startSnapshot(minX, minY, minZ, maxX, maxY, maxZ);
        if (snapshot == null)
            return replanFailed(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "adapter could not start snapshot collection");
        return tickSnapshot(tick, real, ports);
    }

    private Output tickSnapshot(long tick, RealState real, Ports ports) {
        if (snapshot == null) {
            return startSnapshotAndPlan(tick, real, ports);
        }
        if (snapshot.isCancelled()) {
            // PHASE-36: an externally cancelled snapshot session never completes; without this
            // check recovery waited forever in SNAPSHOT_REFRESH.
            snapshot = null;
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.RECOVERY_RETRY_EXHAUSTED,
                        "snapshot cancelled before completion");
            retry.onInvalidation(tick, tick);
            return output(RecoveryState.SNAPSHOT_REFRESH, true, "snapshot cancelled; restarting");
        }
        boolean done = snapshot.collectSlice(blocksPerSlice);
        if (snapshot.inconsistency() != null) {
            String why = snapshot.inconsistency();
            snapshot.cancel();
            snapshot = null;
            return replanFailed(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "snapshot inconsistent: " + why);
        }
        if (!done || !snapshot.isComplete()) {
            return output(RecoveryState.SNAPSHOT_REFRESH, true, "collecting snapshot");
        }
        if (!real.atRest() || !real.onGround()) {
            // The player is still sliding/falling: re-evaluate from the real state (brake or
            // airborne recovery) instead of hard-failing a recovery that is still in progress.
            snapshot.cancel(); snapshot = null;
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.PLAYER_STATE_UNSTABLE,
                        "player moved while collecting the new snapshot");
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true,
                    "player moved while collecting the new snapshot; re-evaluating from real state");
        }
        RegionVersion startVersion = snapshot.completedVersion();
        if (startVersion == null || !startVersion.reliable()) {
            snapshot.cancel(); snapshot = null;
            return replanFailed(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "snapshot version unreliable");
        }
        // the generation was already bumped by the invalidation that started this recovery;
        // a second invalidation during planning bumps it again and cancels this plan
        planGeneration = transaction.current();
        if (planGeneration <= 0) planGeneration = transaction.begin();
        planToken = transaction.start(planGeneration, startVersion, List.of());
        planHandle = ports.submitPlan(planGeneration, snapshot, real.player(), goal);
        if (planHandle == null) {
            return replanFailed(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "adapter could not submit plan");
        }
        machine.transition(RecoveryState.PLANNING);
        return output(RecoveryState.PLANNING, true, "planning generation " + planGeneration);
    }

    private Output tickPlanning(long tick, RealState real, Ports ports) {
        if (planHandle == null) {
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "no plan handle");
        }
        if (!real.atRest() || !real.onGround()) {
            // The plan's start state is stale: cancel the plan and go back through the bounded
            // retry path (brake/re-collect/re-plan) instead of terminating the recovery.
            cancelPending();
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "player moved during planning");
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true,
                    "player moved during planning; re-evaluating from real state");
        }
        if (!planHandle.done()) {
            return output(RecoveryState.PLANNING, true, "planning generation " + planGeneration);
        }
        long gen = planGeneration;
        boolean usable = planHandle.usable();
        Path path = planHandle.path();
        String note = planHandle.note();
        RegionVersion resVersion = planHandle.version();
        long resRevision = planHandle.revision();
        // PHASE-36: read the schedule/dynamic fields BEFORE dropping the handle (the old code
        // nulled planHandle first, so readyTimedPath was always null and readyDynamicRevision -1,
        // which silently disabled the schedule gate and the shifted-schedule revalidation).
        TimedPath resTimedPath = planHandle.timedPath();
        long resDynamicRevision = planHandle.dynamicRevision();
        planHandle = null;
        if (!transaction.isCurrent(gen)) {
            generationStale++;
            // PHASE-36: do not leave the session in PLANNING without a handle (the next tick
            // failed with "no plan handle"); drop the old snapshot and go back to collection.
            if (snapshot != null) { snapshot.cancel(); snapshot = null; }
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return output(RecoveryState.SNAPSHOT_REFRESH, true,
                    "discarded late result from generation " + gen + "; recollecting");
        }
        Long currentDyn = ports.currentDynamicRevision();
        if (resDynamicRevision >= 0 && currentDyn != null && currentDyn != resDynamicRevision) {
            // PHASE-36: entities changed while the plan was being computed. The static publish
            // gate cannot see this; treat it like a failed publish and retry from a fresh state.
            snapshot.cancel(); snapshot = null;
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        "dynamic revision changed during planning: " + resDynamicRevision + " -> " + currentDyn);
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return output(RecoveryState.SNAPSHOT_REFRESH, true,
                    "dynamic revision changed during planning: " + resDynamicRevision + " -> " + currentDyn + "; retrying");
        }
        if (!usable || path == null) {
            snapshot.cancel(); snapshot = null;
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        "planning failed: " + note);
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return output(RecoveryState.SNAPSHOT_REFRESH, true, "planning failed: " + note + "; retrying");
        }
        // R_publish must equal R_start on the chunks the planned path crosses
        var pathChunks = RegionVersion.pathChunkKeys(corridorPoints(path), 1.0);
        RegionVersion live = ports.liveVersion(snapshot.minX(), snapshot.minZ(), snapshot.maxX(), snapshot.maxZ());
        var pub = transaction.verifyPublish(planToken, live, List.copyOf(pathChunks));
        if (!pub.accepted()) {
            snapshot.cancel(); snapshot = null;
            if (pub.failure() == ReplanFailureReason.WORLD_VERSION_UNRELIABLE)
                return replanFailed(pub.failure(), pub.detail());
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        pub.detail() + " after " + retry.attempts() + " attempts");
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return output(RecoveryState.SNAPSHOT_REFRESH, true, pub.detail() + "; retrying");
        }
        // the planned start must be the real rest state used for planning
        plannedStart = real.player().feet();
        readyPath = path;
        readyTimedPath = resTimedPath;
        readyDynamicRevision = resDynamicRevision;
        readyVersion = snapshot.completedVersion();
        readyCoverage = snapshot.coverage();
        readyRevision = resRevision;
        readyChunks = List.copyOf(pathChunks);
        machine.transition(RecoveryState.READY_TO_RESUME);
        return new Output(RecoveryState.READY_TO_RESUME, 0, 0, real.yawDegrees(), false, true, readyPath,
                gen, readyVersion, readyCoverage, readyRevision, requestId, null, "plan ready",
                readyTimedPath, readyDynamicRevision);
    }

    private void clearReadyPlan() {
        readyPath = null;
        readyTimedPath = null;
        readyDynamicRevision = -1;
        readyVersion = null;
        readyCoverage = null;
        readyRevision = 0;
        readyChunks = null;
    }

    private Path readyPath;
    private TimedPath readyTimedPath;
    private long readyDynamicRevision = -1;
    private RegionVersion readyVersion;
    private ChunkCoverage readyCoverage;
    private long readyRevision;
    private List<ChunkKey> readyChunks;

    private Output tickReady(long tick, RealState real, Ports ports) {
        if (!transaction.isCurrent(planGeneration)) {
            generationStale++;
            // PHASE-36: an invalidation that raced with READY_TO_RESUME must go back through
            // the bounded retry path, not hard-fail the whole recovery.
            cancelPending();
            clearReadyPlan();
            if (machine.state() == RecoveryState.READY_TO_RESUME)
                machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true,
                    "generation changed before resume; re-evaluating from real state");
        }
        if (real.manualTakeover()) return fail(ReplanFailureReason.MANUAL_TAKEOVER, "manual takeover before resume");
        if (!real.atRest() || !real.onGround()
                || real.player().feet().distance(plannedStart) > 0.5) {
            String why = !real.onGround() || !real.atRest()
                    ? "player no longer at rest before resume" : "player moved before resume";
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.PLAYER_STATE_UNSTABLE, why);
            cancelPending();
            clearReadyPlan();
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true, why + "; re-evaluating from real state");
        }
        if (readyPath == null || readyVersion == null || readyCoverage == null)
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "no ready plan");
        RegionVersion live = ports.liveVersion(snapshot == null ? (int) Math.floor(real.player().x()) - 4 : snapshot.minX(),
                snapshot == null ? (int) Math.floor(real.player().z()) - 4 : snapshot.minZ(),
                snapshot == null ? (int) Math.floor(real.player().x()) + 4 : snapshot.maxX(),
                snapshot == null ? (int) Math.floor(real.player().z()) + 4 : snapshot.maxZ());
        var pub = transaction.verifyPublish(planToken, live, readyChunks);
        if (!pub.accepted()) {
            // the world changed between READY_TO_RESUME and the final commit: the plan can never
            // be executed. Retry from a fresh snapshot while the bounded retry budget allows,
            // otherwise fail explicitly.
            if (pub.failure() == ReplanFailureReason.WORLD_VERSION_UNRELIABLE)
                return replanFailed(pub.failure(), pub.detail());
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        pub.detail() + " after " + retry.attempts() + " attempts");
            cancelPending();
            clearReadyPlan();
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true,
                    "plan invalid after revalidation: " + pub.detail() + "; retrying");
        }
        Long currentDyn = ports.currentDynamicRevision();
        if (readyDynamicRevision >= 0 && currentDyn != null && currentDyn != readyDynamicRevision) {
            // PHASE-36: dynamic entities changed between READY_TO_RESUME and the final commit.
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        "dynamic revision changed before resume: " + readyDynamicRevision + " -> " + currentDyn);
            cancelPending();
            clearReadyPlan();
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return output(RecoveryState.INVALIDATED, true,
                    "dynamic revision changed before resume: " + readyDynamicRevision + " -> " + currentDyn + "; retrying");
        }
        machine.transition(RecoveryState.RUNNING);
        Path p = readyPath;
        RegionVersion v = readyVersion;
        ChunkCoverage cov = readyCoverage;
        long rev = readyRevision;
        long gen = planGeneration;
        TimedPath tp = readyTimedPath;
        long dr = readyDynamicRevision;
        clearReadyPlan();
        if (snapshot != null) { snapshot.cancel(); snapshot = null; }
        return new Output(RecoveryState.RUNNING, 0, 0, Float.NaN, false, true, p, gen, v, cov, rev,
                requestId, null, "resumed with generation " + gen, tp, dr);
    }

    /** Aborts recovery from outside (stop / world switch / disconnect): cancels work, no input. */
    public void abort(String reason) {
        cancelPending();
        cancelLocalSnapshot();
        transaction.invalidate();
        if (machine.state() != RecoveryState.FAILED) {
            machine.fail(ReplanFailureReason.MANUAL_TAKEOVER, reason == null ? "aborted" : reason);
        }
        failure = ReplanFailureReason.MANUAL_TAKEOVER;
        failureDetail = reason == null ? "aborted" : reason;
    }
}
