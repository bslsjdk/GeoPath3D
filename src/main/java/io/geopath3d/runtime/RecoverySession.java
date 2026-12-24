package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;

import java.util.List;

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
        /** PHASE-24: optional diagnostics; default 0 keeps old adapters compatible. */
        default int restartCount() { return 0; }
        default long scannedBlocks() { return 0; }
        default long versionInconsistencies() { return 0; }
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
    }

    /** Adapter ports; all live reads happen on the caller's thread. */
    public interface Ports {
        /** Fresh immutable snapshot of the local area (current terrain) for brake/airborne checks. */
        EnvironmentSnapshot localSnapshot(PlayerState player);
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
    }

    public record Output(RecoveryState state, double forward, double sideways, float yawDegrees,
                         boolean jump, boolean releaseInput, Path readyPath, long generation,
                         RegionVersion version, ChunkCoverage coverage, long revision,
                         long requestId, ReplanFailureReason failure, String detail) {
        static Output of(RecoveryState s, boolean release, String detail) {
            return new Output(s, 0, 0, Float.NaN, false, release, null, 0, null, null, 0, 0, null, detail);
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
    public int localBlocksPerSlice() { return localBlocksPerSlice; }
    public String lastChunkStatus() { return lastChunkStatus; }
    public AABB envelopeBounds() { return envelopeBounds; }
    public java.util.Set<ChunkKey> envelopeChunks() { return envelopeChunks; }
    public long trajectoryGeneration() { return trajectoryGeneration; }
    public long lastEnvelopeVersion() { return lastEnvelopeVersion; }

    /** PHASE-23: the validated braking samples (for tests/diagnostics); null when not braking. */
    public List<ActionTrajectory.Sample> brakePlanSamples() {
        return brakePlan == null ? null : brakePlan.samples();
    }
    private int generationStale;

    /** Resets the session for a brand-new execution (fresh goal/request, RUNNING). */
    public void beginExecution(Vector3 goal, long requestId, Object worldToken, String dimension) {
        cancelPending();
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
        } else {
            // A new invalidation arrived while already recovering: merge it into the pending
            // retry window (never a parallel recovery), but invalidate the current generation
            // so an in-flight plan can never publish.
            this.invalidationReason = reason == null ? "invalidated again" : reason;
            if (st == RecoveryState.PLANNING || st == RecoveryState.READY_TO_RESUME) {
                cancelPending();
                machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            } else if (st == RecoveryState.SNAPSHOT_REFRESH) {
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

    /** Advances recovery by one tick using the real observed player state. */
    public Output tick(long tick, RealState real, Ports ports) {
        if (machine.state() == RecoveryState.RUNNING) {
            // still running the original path: the adapter keeps executing it; the session
            // itself does not issue inputs outside recovery
            return new Output(RecoveryState.RUNNING, 0, 0, Float.NaN, false, false, null,
                    transaction.current(), null, null, 0, requestId, null, "");
        }
        if (machine.state() == RecoveryState.FAILED)
            return Output.of(machine.state(), true, failureDetail);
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
        switch (machine.state()) {
            case INVALIDATED -> {
                // A new invalidation event may arrive while a recovery is in progress; it is
                // merged into the pending retry window (bounded), never a parallel recovery.
                if (real.onGround() && real.atRest()) {
                    machine.transition(RecoveryState.SNAPSHOT_REFRESH);
                    return startSnapshotAndPlan(tick, real, ports);
                }
                if (real.onGround()) {
                    return startBraking(tick, real, ports);
                }
                return startAirborneRecovery(tick, real, ports);
            }
            case BRAKING -> { return tickBraking(tick, real, ports); }
            case AIRBORNE_RECOVERY -> { return tickAirborne(tick, real, ports); }
            case SNAPSHOT_REFRESH -> { return tickSnapshot(tick, real, ports); }
            case PLANNING -> { return tickPlanning(tick, real, ports); }
            case READY_TO_RESUME -> { return tickReady(tick, real, ports); }
            case REPLAN_FAILED -> { return Output.of(RecoveryState.REPLAN_FAILED, true, failureDetail); }
            default -> { return Output.of(machine.state(), true, failureDetail); }
        }
    }

    private Output fail(ReplanFailureReason reason, String detail) {
        failure = reason;
        failureDetail = detail == null ? "" : detail;
        cancelPending();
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

    private Output startBraking(long tick, RealState real, Ports ports) {
        EnvironmentSnapshot local = ports.localSnapshot(real.player());
        if (local == null || !local.hasSurfaceProperties())
            return fail(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "local snapshot has no surface properties for braking");
        var profile = MinecraftPlayerProfiles.fromState(real.player(), null, null, false);
        // motion parameters come from the adapter through the profile: the ports' local snapshot
        // is queried with the profile's motion when present; otherwise use a default profile
        // constructed from the observed state (the caller's adapter sets motion parameters on
        // the session through setMotion below).
        if (motion == null)
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "motion parameters unavailable for braking");
        profile = MinecraftPlayerProfiles.fromState(real.player(), motion,
                new io.geopath3d.action.SnapshotMotionQuery(local), true);
        var result = BrakePlanner.plan(local, motion, profile, real.player().feet(),
                new Vector3(real.velocityX(), real.velocityY(), real.velocityZ()),
                real.onGround(), real.yawDegrees(), null, maxTicks);
        if (!result.ok()) return fail(result.reason(), result.detail());
        brakePlan = result.plan();
        brakeTick = 0;
        machine.transition(RecoveryState.BRAKING);
        return new Output(RecoveryState.BRAKING, 0, 0, real.yawDegrees(), false, true, null,
                transaction.current(), null, null, 0, requestId, null, "braking " + brakePlan.ticks() + " ticks");
    }

    private io.geopath3d.action.MotionParameters motion;
    /** Adapter sets the real motion parameters for brake planning. */
    public void setMotion(io.geopath3d.action.MotionParameters motion) { this.motion = motion; }

    private Output tickBraking(long tick, RealState real, Ports ports) {
        if (brakePlan == null) return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, "no brake plan");
        brakeTick++;
        if (!real.onGround()) {
            // the coasting player left the ground unexpectedly: braking was not safe
            return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, "player left the ground during braking");
        }
        // the player must follow the validated zero-input braking trajectory
        int idx = Math.min(brakeTick, brakePlan.samples().size() - 1);
        Vector3 want = brakePlan.samples().get(idx).position();
        double err = real.player().feet().distance(want);
        if (err > brakeDeviation) {
            return fail(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                    "braking trajectory deviation " + err + " at tick " + brakeTick);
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

    private Output startAirborneRecovery(long tick, RealState real, Ports ports) {
        if (inFlightAction == null)
            return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "player is airborne and there is no validated in-flight landing trajectory");
        EnvironmentSnapshot local = ports.localSnapshot(real.player());
        if (local == null || !local.hasSurfaceProperties())
            return fail(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "local snapshot has no surface properties for airborne recovery");
        if (motion == null)
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "motion parameters unavailable for airborne recovery");
        // the airborne body is not ground-navigation eligible, so build the movement profile
        // directly from the real width/height and motion parameters (no eligibility shortcut)
        var profile = io.geopath3d.movement.MovementProfile.builder("minecraft_player",
                        new io.geopath3d.geometry.BoxShape(AABB.of(-real.player().width() / 2, 0,
                                -real.player().width() / 2, real.player().width() / 2,
                                real.player().height(), real.player().width() / 2)))
                .maxHorizontalStep(0.5).maxUpStep(motion.stepHeight()).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05)
                .motion(motion)
                .environmentQuery(new io.geopath3d.action.SnapshotMotionQuery(local))
                .requireEnvironmentParameters(true)
                .build();
        var world = new io.geopath3d.environment.CollisionWorld(local);
        var support = new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
        JumpDynamics.State st = new JumpDynamics.State(real.player().feet(),
                new Vector3(real.velocityX(), real.velocityY(), real.velocityZ()), false,
                real.yawDegrees(), false);
        var res = AirborneRecovery.check(local, profile, inFlightAction, inFlightTick, st, null, support);
        if (!res.safe()) return fail(res.reason(), res.detail());
        continuation = res.continuation();
        continuationIndex = 0;
        machine.transition(RecoveryState.AIRBORNE_RECOVERY);
        return tickAirborne(tick, real, ports);
    }

    private Output tickAirborne(long tick, RealState real, Ports ports) {
        if (continuation == null || continuation.isEmpty()) {
            if (real.onGround() && real.atRest()) {
                machine.transition(RecoveryState.SNAPSHOT_REFRESH);
                return startSnapshotAndPlan(tick, real, ports);
            }
            return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "no remaining landing trajectory");
        }
        if (continuationIndex >= continuation.size()) {
            if (!real.onGround() || !real.atRest())
                return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "landing trajectory ended but player is not at rest");
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return startSnapshotAndPlan(tick, real, ports);
        }
        ActionTrajectory.Sample sample = continuation.get(continuationIndex);
        // verify the real state is still close to the predicted continuation sample
        double err = real.player().feet().distance(sample.position());
        if (continuationIndex > 0 && err > 0.5) {
            return fail(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "airborne recovery deviated by " + err + " at sample " + sample.tick());
        }
        var ctl = sample.control();
        continuationIndex++;
        boolean landed = sample.onGround() && continuationIndex >= continuation.size();
        if (landed) {
            // the continuation includes the landing braking tail; the next tick sees the real
            // rest state and starts a fresh snapshot + plan
            return new Output(RecoveryState.AIRBORNE_RECOVERY, 0, 0, real.yawDegrees(), false, true, null,
                    transaction.current(), null, null, 0, requestId, null, "landed; awaiting rest");
        }
        return new Output(RecoveryState.AIRBORNE_RECOVERY, ctl.forward(), ctl.sideways(),
                real.yawDegrees(), ctl.jumping(), false, null, transaction.current(), null, null, 0,
                requestId, null, "airborne recovery sample " + sample.tick());
    }

    private Output startSnapshotAndPlan(long tick, RealState real, Ports ports) {
        if (!retry.pending()) retry.onInvalidation(tick, tick);
        if (retry.exhausted())
            return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                    "replanning attempts exhausted (" + retry.attempts() + "/" + retry.maxAttempts() + ")");
        if (!retry.ready(tick)) {
            return Output.of(RecoveryState.SNAPSHOT_REFRESH, true,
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
        boolean done = snapshot.collectSlice(blocksPerSlice);
        if (snapshot.inconsistency() != null) {
            String why = snapshot.inconsistency();
            snapshot.cancel();
            snapshot = null;
            return replanFailed(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "snapshot inconsistent: " + why);
        }
        if (!done || !snapshot.isComplete()) {
            return Output.of(RecoveryState.SNAPSHOT_REFRESH, true, "collecting snapshot");
        }
        if (!real.atRest() || !real.onGround()) {
            snapshot.cancel(); snapshot = null;
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE,
                    "player moved while collecting the new snapshot");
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
        return Output.of(RecoveryState.PLANNING, true, "planning generation " + planGeneration);
    }

    private Output tickPlanning(long tick, RealState real, Ports ports) {
        if (planHandle == null) {
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "no plan handle");
        }
        if (!real.atRest() || !real.onGround()) {
            planHandle.cancel(); planHandle = null;
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "player moved during planning");
        }
        if (!planHandle.done()) {
            return Output.of(RecoveryState.PLANNING, true, "planning generation " + planGeneration);
        }
        long gen = planGeneration;
        boolean usable = planHandle.usable();
        Path path = planHandle.path();
        String note = planHandle.note();
        RegionVersion resVersion = planHandle.version();
        long resRevision = planHandle.revision();
        planHandle = null;
        if (!transaction.isCurrent(gen)) {
            generationStale++;
            return Output.of(RecoveryState.PLANNING, true, "discarded late result from generation " + gen);
        }
        if (!usable || path == null) {
            snapshot.cancel(); snapshot = null;
            if (retry.exhausted())
                return replanFailed(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED,
                        "planning failed: " + note);
            machine.transition(RecoveryState.SNAPSHOT_REFRESH);
            return Output.of(RecoveryState.SNAPSHOT_REFRESH, true, "planning failed: " + note + "; retrying");
        }
        // R_publish must equal R_start on the chunks the planned path crosses
        var pathChunks = RegionVersion.pathChunkKeys(path.waypoints(), 1.0);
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
            return Output.of(RecoveryState.SNAPSHOT_REFRESH, true, pub.detail() + "; retrying");
        }
        // the planned start must be the real rest state used for planning
        plannedStart = real.player().feet();
        readyPath = path;
        readyVersion = snapshot.completedVersion();
        readyCoverage = snapshot.coverage();
        readyRevision = resRevision;
        readyChunks = List.copyOf(pathChunks);
        machine.transition(RecoveryState.READY_TO_RESUME);
        return new Output(RecoveryState.READY_TO_RESUME, 0, 0, real.yawDegrees(), false, true, readyPath,
                gen, readyVersion, readyCoverage, readyRevision, requestId, null, "plan ready");
    }

    private Path readyPath;
    private RegionVersion readyVersion;
    private ChunkCoverage readyCoverage;
    private long readyRevision;
    private List<ChunkKey> readyChunks;

    private Output tickReady(long tick, RealState real, Ports ports) {
        if (!transaction.isCurrent(planGeneration)) {
            generationStale++;
            return fail(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, "generation changed before resume");
        }
        if (real.manualTakeover()) return fail(ReplanFailureReason.MANUAL_TAKEOVER, "manual takeover before resume");
        if (!real.atRest() || !real.onGround())
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "player no longer at rest before resume");
        if (real.player().feet().distance(plannedStart) > 0.5)
            return fail(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "player moved before resume");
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
            readyPath = null;
            retry.onInvalidation(tick, tick);
            machine.transition(RecoveryState.INVALIDATED);
            return Output.of(RecoveryState.INVALIDATED, true,
                    "plan invalid after revalidation: " + pub.detail() + "; retrying");
        }
        machine.transition(RecoveryState.RUNNING);
        Path p = readyPath;
        RegionVersion v = readyVersion;
        ChunkCoverage cov = readyCoverage;
        long rev = readyRevision;
        long gen = planGeneration;
        readyPath = null;
        if (snapshot != null) { snapshot.cancel(); snapshot = null; }
        return new Output(RecoveryState.RUNNING, 0, 0, Float.NaN, false, true, p, gen, v, cov, rev,
                requestId, null, "resumed with generation " + gen);
    }

    /** Aborts recovery from outside (stop / world switch / disconnect): cancels work, no input. */
    public void abort(String reason) {
        cancelPending();
        transaction.invalidate();
        if (machine.state() != RecoveryState.FAILED) {
            machine.fail(ReplanFailureReason.MANUAL_TAKEOVER, reason == null ? "aborted" : reason);
        }
        failure = ReplanFailureReason.MANUAL_TAKEOVER;
        failureDetail = reason == null ? "aborted" : reason;
    }
}
