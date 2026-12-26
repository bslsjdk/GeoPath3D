package io.geopath3d.fabric;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.geometry.AABB;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RecoverySession;
import io.geopath3d.runtime.RecoveryState;
import io.geopath3d.runtime.TimedPath;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.ReplanFailureReason;
import io.geopath3d.runtime.WorldStateSource;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.DynamicRevision;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;

import java.util.concurrent.CompletableFuture;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-23: Fabric binding of {@link RecoverySession}. Client thread only for all live reads
 * (world, player, snapshots, input); the planner worker only ever receives the immutable
 * snapshot built by the client-thread collector.
 *
 * On a valid invalidation the original input is released at once and the session decides from
 * the REAL player state: rest -> fresh snapshot -> plan; moving on ground -> validated braking
 * -> fresh snapshot -> plan; airborne -> only a still-safe landing trajectory continues. The
 * new plan is committed only after R_start == R_publish, real rest, generation still current
 * and no manual takeover; otherwise input stays released and the concrete reason is reported.
 */
public final class FabricRuntimeRecovery {
    private final RecoverySession session;
    private final FabricNavigationService service;
    private FabricWorldStateSource source;
    private ClientWorld world;
    private java.util.function.LongSupplier nowTickSupplier;
    private String dimension;
    private long requestId;
    private Vector3 goal;
    private MotionParameters motion;
    private long tick;
    private RecoverySession.PlanHandle activePlan;
    private RecoverySession.SnapshotSession activeSnapshot;
    private long planGeneration;
    private CompletableFuture<FabricNavigationService.Result> future;
    private volatile FabricNavigationService.Result planResult;
    private Path readyPath;
    private RegionVersion readyVersion;
    private ChunkCoverage readyCoverage;
    private long readyRevision;
    private String lastNote = "";
    private int recoveryCount, generationStale;
    private long recoveryStartTick = -1, lastRecoveryTicks;
    private long maxRecoveryTicks;
    private int localBlocksPerSlice = 1024;
    private long sessionEpoch;
    private static final java.util.concurrent.atomic.AtomicLong GLOBAL_EPOCH = new java.util.concurrent.atomic.AtomicLong(1);
    // PHASE-24 metrics
    private int localSnapshotRestarts;
    private long localSnapshotDisplacements;
    private long maxLocalDisplacementScaled;
    private int lastLocalSliceBlocks;
    private double maxBrakeStartError;
    public record TraceRow(long localTick, double x, double y, double z, double vx, double vy, double vz,
                           boolean onGround, float yaw, double forward, double sideways, boolean jumping,
                           String state, long generation, long trajectoryGeneration,
                           double envVersion, long chunkLifecycle, double envMinX, double envMinY, double envMinZ,
                           double envMaxX, double envMaxY, double envMaxZ) {}
    private final List<TraceRow> trace = new ArrayList<>();
    public List<TraceRow> trace() { return List.copyOf(trace); }
    public void clearTrace() { trace.clear(); }

    public FabricRuntimeRecovery(FabricNavigationService service, int maxAttempts, int coalesceTicks) {
        if (service == null) throw new IllegalArgumentException("service required");
        this.service = service;
        this.session = new RecoverySession(maxAttempts, coalesceTicks, 4096, 60);
        this.session.setLocalBlocksPerSlice(localBlocksPerSlice);
    }

    public RecoveryState state() { return session.state(); }
    public boolean isRecovering() { return session.isRecovering(); }
    public ReplanFailureReason failure() { return session.failure(); }
    public String failureDetail() { return session.failureDetail(); }
    public String note() { return lastNote; }
    public long generation() { return session.generation(); }
    public int recoveryCount() { return recoveryCount; }
    public int generationStaleCount() { return session.generationStaleCount(); }
    public long lastRecoveryTicks() { return lastRecoveryTicks; }
    public long maxRecoveryTicks() { return maxRecoveryTicks; }
    public Path readyPath() { return readyPath; }
    public RegionVersion readyVersion() { return readyVersion; }
    public ChunkCoverage readyCoverage() { return readyCoverage; }
    public long readyRevision() { return readyRevision; }
    public long requestId() { return requestId; }
    public String chunkStatus() { return session.chunkStatus(); }
    public AABB envelopeBounds() { return session.envelopeBounds(); }
    public int brakeRecomputations() { return session.brakeRecomputations(); }
    public int airborneRecomputations() { return session.airborneRecomputations(); }
    public int relatedEnvelopeInvalidations() { return session.relatedEnvelopeInvalidations(); }
    public int unrelatedEnvelopeChanges() { return session.unrelatedEnvelopeChanges(); }
    public long trajectoryGeneration() { return session.trajectoryGeneration(); }
    public int localBlocksPerSlice() { return localBlocksPerSlice; }
    public void setLocalBlocksPerSlice(int n) {
        this.localBlocksPerSlice = Math.max(64, n);
        this.session.setLocalBlocksPerSlice(this.localBlocksPerSlice);
    }
    public long sessionEpoch() { return sessionEpoch; }
    /** Client disconnect / session teardown: invalidate epoch, abort session, cancel futures. */
    public void onDisconnect(String reason) {
        GLOBAL_EPOCH.incrementAndGet();
        sessionEpoch = GLOBAL_EPOCH.get();
        abort(reason);
    }

    // PHASE-25: dynamic entity bridge (set by FabricNavigationExecution)
    private java.util.function.Supplier<Long> dynamicRevisionSupplier;
    private java.util.function.Supplier<List<EntityObservation>> observationsSupplier;
    /** PHASE-26: absolute tick supplier for dynamic replanning (same tick axis as observations). */
    public void setNowTickSupplier(java.util.function.LongSupplier supplier) { this.nowTickSupplier = supplier; }

    public void setDynamicBridge(java.util.function.Supplier<Long> revisionSupplier,
                                 java.util.function.Supplier<List<EntityObservation>> observationsSupplier) {
        this.dynamicRevisionSupplier = revisionSupplier;
        this.observationsSupplier = observationsSupplier;
    }

    /** Starts a recovery episode for the given invalidation; releases original control input. */
    public void begin(FabricWorldStateSource source, ClientWorld world, String dimension, long requestId,
                      Vector3 goal, MotionParameters motion, Action inFlight, int actionTick,
                      PlayerInputAdapter input, String reason) {
        if (source == null || world == null || goal == null || motion == null)
            throw new IllegalArgumentException("source, world, goal and motion required");
        this.source = source;
        this.world = world;
        this.dimension = dimension;
        this.requestId = requestId;
        this.goal = goal;
        this.motion = motion;
        this.readyPath = null;
        this.readyVersion = null;
        this.readyCoverage = null;
        this.activePlan = null;
        this.activeSnapshot = null;
        this.planResult = null;
        this.future = null;
        this.recoveryStartTick = -1;
        session.setMotion(motion);
        session.beginExecution(goal, requestId, world, dimension);
        // PHASE-33: begin on the same absolute tick axis used by tick() and submitDynamic
        this.tick = nowTickSupplier != null ? nowTickSupplier.getAsLong() : io.geopath3d.runtime.TickClock.current();
        // invalidate bumps the generation and records the in-flight action
        session.invalidate(this.tick, reason, inFlight, actionTick);
        // stop issuing the original path's controls at once; the real player may still coast
        if (input != null) input.apply(0, 0, false);
    }

    /** Client thread: one tick of the recovery. Returns the real control output to apply. */
    public RecoverySession.Output tick(ClientPlayerEntity player, ClientWorld currentWorld,
                                       PlayerInputAdapter input) {
        if (session.state() == RecoveryState.RUNNING) {
            return new RecoverySession.Output(RecoveryState.RUNNING, 0, 0, Float.NaN, false, false,
                    readyPath, session.generation(), readyVersion, readyCoverage, readyRevision,
                    requestId, null, "");
        }
        if (session.state() == RecoveryState.FAILED) {
            return new RecoverySession.Output(RecoveryState.FAILED, 0, 0, Float.NaN, false, true,
                    null, session.generation(), null, null, 0, requestId, session.failure(), session.failureDetail());
        }
        if (player == null || currentWorld == null || currentWorld != world) {
            session.abort("world gone or changed");
            return failed("world gone or changed");
        }
        // PHASE-33: absolute client tick axis (was a local tick++ starting at 0, mixing local
        // durations with absolute prediction-window ticks in dynamicRiskInEnvelope).
        tick = nowTickSupplier != null ? nowTickSupplier.getAsLong() : io.geopath3d.runtime.TickClock.current();
        if (recoveryStartTick < 0) recoveryStartTick = tick;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        var vel = player.getVelocity();
        boolean manual = input != null && input.pollManualTakeover();
        RecoverySession.RealState real = new RecoverySession.RealState(ps, vel.x, vel.y, vel.z,
                player.getYaw(), manual, world, dimension);
        RecoverySession.Ports ports = new RecoverySession.Ports() {
            @Override public EnvironmentSnapshot localSnapshot(PlayerState p) {
                // never used by Phase 24 session (bounded local snapshot session used instead)
                return null;
            }
            @Override public RecoverySession.SnapshotSession startLocalSnapshot(int minX, int minY, int minZ,
                                                                                 int maxX, int maxY, int maxZ) {
                return startCollect(player, minX, minY, minZ, maxX, maxY, maxZ);
            }
            @Override public RegionVersion liveVersionForChunks(java.util.Set<io.geopath3d.runtime.ChunkKey> chunks) {
                return RegionVersion.captureForChunks(source, world, dimension, chunks);
            }
            @Override public WorldStateSource.ChangeRange changesBetween(long sinceEnvironmentVersion) {
                return source.changesBetween(sinceEnvironmentVersion);
            }
            @Override public boolean supportsChangeTracking() {
                return source.supportsChangeTracking();
            }
            @Override public Long currentDynamicRevision() {
                return dynamicRevisionSupplier == null ? null : dynamicRevisionSupplier.get();
            }
            @Override public boolean dynamicRiskInEnvelope(long nowTick, List<AABB> remainingVolumes) {
                if (observationsSupplier == null) return false;
                var obs = observationsSupplier.get();
                if (obs == null || obs.isEmpty()) return false;
                for (EntityObservation o : obs) {
                    if (o.isExpiredAt(nowTick)) return true; // expired observation = risk
                    try {
                        var p = o.predict(nowTick);
                        // capability: UNKNOWN -> risk (never treated as static)
                        if (!"CONSTANT_VELOCITY".equals(p.motionKind())) return true;
                        for (AABB vol : remainingVolumes) {
                            // sweep obstacle across the whole window; inflate by max error
                            long lo = Math.max(nowTick, p.validFromTick());
                            long hi = Math.min(nowTick + 40, p.validToTick());
                            if (hi < lo) return true;
                            AABB b = p.conservativeBoundsOver(lo, hi);
                            double err = p.maxErrorOver(lo, hi);
                            if (!Double.isFinite(err)) return true;
                            AABB inflated = new AABB(
                                    new Vector3(b.minX() - err, b.minY() - err, b.minZ() - err),
                                    new Vector3(b.maxX() + err, b.maxY() + err, b.maxZ() + err));
                            if (vol.intersects(inflated)) return true;
                        }
                    } catch (RuntimeException ex) {
                        return true; // cannot prove safety -> risk
                    }
                }
                return false;
            }
            @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ,
                                                                          int maxX, int maxY, int maxZ) {
                return startCollect(player, minX, minY, minZ, maxX, maxY, maxZ);
            }
            @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snap,
                                                                   PlayerState start, Vector3 g) {
                return submit(generation, snap, start, g);
            }
            @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
                return RegionVersion.capture(source, world, dimension, minX, minZ, maxX, maxZ);
            }
        };
        RecoverySession.Output out = session.tick(tick, real, ports);
        lastNote = out.detail() == null ? "" : out.detail();
        AABB eb = session.currentEnvelope() != null ? session.currentEnvelope().bounds : null;
        float outYaw = Float.isNaN(out.yawDegrees()) ? real.yawDegrees() : out.yawDegrees();
        // record the input this tick is about to emit (applied by the caller right after)
        double fwd = out.releaseInput() ? 0 : out.forward();
        double side = out.releaseInput() ? 0 : out.sideways();
        boolean jmp = !out.releaseInput() && out.jump();
        long lc = source.chunkLifecycleVersion((int) Math.floor(ps.x()), (int) Math.floor(ps.z()));
        trace.add(new TraceRow(tick, ps.x(), ps.y(), ps.z(), vel.x, vel.y, vel.z, ps.onGround(),
                outYaw, fwd, side, jmp, out.state().name(), out.generation(),
                session.trajectoryGeneration(), source.environmentVersion(), lc,
                eb != null ? eb.minX() : 0, eb != null ? eb.minY() : 0, eb != null ? eb.minZ() : 0,
                eb != null ? eb.maxX() : 0, eb != null ? eb.maxY() : 0, eb != null ? eb.maxZ() : 0));
        if (out.state() == RecoveryState.READY_TO_RESUME || out.state() == RecoveryState.RUNNING) {
            if (out.readyPath() != null) {
                readyPath = out.readyPath();
                readyVersion = out.version();
                readyCoverage = out.coverage();
                readyRevision = out.revision();
            }
        }
        if (out.state() == RecoveryState.FAILED) {
            lastRecoveryTicks = tick - recoveryStartTick;
            maxRecoveryTicks = Math.max(maxRecoveryTicks, lastRecoveryTicks);
            if (activePlan != null) activePlan.cancel();
            activePlan = null;
            if (input != null) input.release();
        }
        if (out.state() == RecoveryState.RUNNING) {
            lastRecoveryTicks = tick - recoveryStartTick;
            maxRecoveryTicks = Math.max(maxRecoveryTicks, lastRecoveryTicks);
            recoveryCount++;
        }
        return out;
    }

    private RecoverySession.Output failed(String why) {
        return new RecoverySession.Output(RecoveryState.FAILED, 0, 0, Float.NaN, false, true,
                null, session.generation(), null, null, 0, requestId,
                ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION, why);
    }



    private RecoverySession.SnapshotSession startCollect(ClientPlayerEntity player, int minX, int minY, int minZ,
                                                         int maxX, int maxY, int maxZ) {
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        var svc = new FabricWorldSnapshotService(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 4096);
        svc.setPlayerContext(player);
        var sess = new FabricSnapshotSession(svc, minX, minY, minZ, maxX, maxY, maxZ);
        activeSnapshot = sess;
        return sess;
    }

    /** PHASE-24 per-tick slice timing sampler (nanos), only recorded on client thread. */
    public static final List<Long> SLICE_NANOS = new ArrayList<>();

    /** Snapshot session backed by a FabricWorldSnapshotService (client thread). */
    private static final class FabricSnapshotSession implements RecoverySession.SnapshotSession, SnapshotHolder {
        final FabricWorldSnapshotService svc;
        final int minX, minY, minZ, maxX, maxY, maxZ;
        FabricSnapshotSession(FabricWorldSnapshotService svc, int minX, int minY, int minZ,
                              int maxX, int maxY, int maxZ) {
            this.svc = svc;
            this.minX = minX; this.minY = minY; this.minZ = minZ;
            this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
        }
        @Override public boolean collectSlice(int blocks) {
            long t0 = System.nanoTime();
            boolean done = svc.collectSlice(Math.min(blocks, 1024));
            synchronized (SLICE_NANOS) {
                SLICE_NANOS.add(System.nanoTime() - t0);
                if (SLICE_NANOS.size() > 50000) SLICE_NANOS.remove(0);
            }
            return done;
        }
        @Override public boolean isComplete() { return svc.isComplete(); }
        @Override public String inconsistency() { return svc.inconsistency(); }
        @Override public EnvironmentSnapshot snapshot() { return svc.buildResult().snapshot(); }
        @Override public ChunkCoverage coverage() { return svc.coverage(); }
        @Override public RegionVersion completedVersion() { return svc.completedVersion(); }
        @Override public long contentRevision() { return svc.contentRevision(); }
        @Override public void cancel() { svc.cancel(); }
        @Override public boolean isCancelled() { return svc.isCancelled(); }
        @Override public long scannedBlocks() { return svc.scannedBlocks(); }
        @Override public int restartCount() { return svc.restartCount(); }
        @Override public long versionInconsistencies() { return svc.restartCount(); }
        @Override public String chunkStatus() {
            if (svc.inconsistency() != null) return "CHUNK_DATA_INCOMPLETE";
            if (svc.isComplete()) return "CHUNK_READY";
            return "CHUNK_RELOADING";
        }
        @Override public int minX() { return minX; } @Override public int minY() { return minY; }
        @Override public int minZ() { return minZ; } @Override public int maxX() { return maxX; }
        @Override public int maxY() { return maxY; } @Override public int maxZ() { return maxZ; }
        @Override public FabricWorldSnapshotService service() { return svc; }
    }

    /** PHASE-34: hard bounds for the goal-snap recovery retry (blocks). */
    public static final double MAX_SNAP_GOAL_DISTANCE = 0.75;
    public static final double MAX_SNAP_ARRIVAL_DISTANCE = 0.75;

    private RecoverySession.PlanHandle submit(long generation, RecoverySession.SnapshotSession snap,
                                              PlayerState start, Vector3 g) {
        planGeneration = generation;
        FabricWorldSnapshotService svc = snapshotService(snap);
        if (svc == null) return null;
        final long epoch = GLOBAL_EPOCH.get();
        long submitNowTick = nowTickSupplier != null
                ? nowTickSupplier.getAsLong() : io.geopath3d.runtime.TickClock.current();
        final Vector3 startFeet = start.feet();
        Handle handle = new Handle(epoch, svc, start, g, startFeet, submitNowTick);
        activePlan = handle;
        handle.start();
        return handle;
    }

    /**
     * PHASE-36: per-plan handle. The previous implementation shared one planResult/future field
     * across every submission and its callbacks only checked the global epoch, so a late result
     * from a cancelled/older plan could overwrite the result of the new plan (and a handle's
     * cancel() cancelled whatever the shared service had active). Each handle now owns its
     * result, future and cancellation state.
     */
    private final class Handle implements RecoverySession.PlanHandle {
        final long epoch;
        final FabricWorldSnapshotService svc;
        final PlayerState start;
        final Vector3 goal;
        final Vector3 startFeet;
        final long submitNowTick;
        volatile FabricNavigationService.Result result;
        volatile CompletableFuture<FabricNavigationService.Result> future;
        volatile boolean cancelled;
        /** PHASE-33: the off-grid snapped-goal retry was already attempted for this plan. */
        private boolean snappedTried;

        Handle(long epoch, FabricWorldSnapshotService svc, PlayerState start, Vector3 g,
               Vector3 startFeet, long submitNowTick) {
            this.epoch = epoch;
            this.svc = svc;
            this.start = start;
            this.goal = g;
            this.startFeet = startFeet;
            this.submitNowTick = submitNowTick;
        }

        void start() {
            future = service.submitDynamic(svc, start, goal, 0.5,
                    io.geopath3d.planning.SearchBudget.unlimited(), world, submitNowTick);
            future.whenComplete((res, ex) -> {
                if (epoch != GLOBAL_EPOCH.get() || cancelled) return;
                result = res != null ? res : new FabricNavigationService.Result(0,
                        NavigationCoordinator.Status.REJECTED, null,
                        "recovery plan failed: " + (ex == null ? "no result" : ex.toString()),
                        0, 0, 0, false, false, null);
            });
        }

        @Override public boolean done() {
            if (cancelled || epoch != GLOBAL_EPOCH.get()) return false;
            FabricNavigationService.Result r = result;
            if (r == null) return false;
            if (!snappedTried && !r.usable() && r.note() != null
                    && r.note().contains("no time-expanded path")) {
                snappedTried = true;
                Vector3 dir = goal.subtract(startFeet);
                double len = Math.sqrt(dir.x() * dir.x() + dir.z() * dir.z());
                double bx = len > 1e-6 ? goal.x() - 0.25 * dir.x() / len : goal.x();
                double bz = len > 1e-6 ? goal.z() - 0.25 * dir.z() / len : goal.z();
                Vector3 snapped = new Vector3(
                        startFeet.x() + Math.rint(bx - startFeet.x()),
                        startFeet.y() + Math.rint(goal.y() - startFeet.y()),
                        startFeet.z() + Math.rint(bz - startFeet.z()));
                if (snapped.distance(goal) >= 1e-6
                        && snapped.distance(goal) <= MAX_SNAP_GOAL_DISTANCE + 1e-9) {
                    result = null;
                    long now = nowTickSupplier != null
                            ? nowTickSupplier.getAsLong() : io.geopath3d.runtime.TickClock.current();
                    future = service.submitDynamic(svc, start, snapped, 0.5,
                            io.geopath3d.planning.SearchBudget.unlimited(), world, now);
                    future.whenComplete((res, ex) -> {
                        if (epoch != GLOBAL_EPOCH.get() || cancelled) return;
                        FabricNavigationService.Result rr = res != null ? res : new FabricNavigationService.Result(0,
                                NavigationCoordinator.Status.REJECTED, null,
                                "recovery plan failed: " + (ex == null ? "no result" : ex.toString()),
                                0, 0, 0, false, false, null);
                        if (rr.usable() && rr.path() != null
                                && rr.path().goal().distance(goal) > MAX_SNAP_ARRIVAL_DISTANCE + 1e-9) {
                            rr = new FabricNavigationService.Result(rr.requestId(),
                                    NavigationCoordinator.Status.REJECTED, null,
                                    "snapped goal arrival " + rr.path().goal().distance(goal)
                                            + " beyond " + MAX_SNAP_ARRIVAL_DISTANCE + " from requested goal",
                                    rr.snapshotRevision(), rr.expandedNodes(), rr.elapsedNanos(),
                                    false, false, rr.regionVersion(), rr.dynamicRevision(),
                                    rr.planStartTick(), rr.predictionWindowEnd(), rr.timedPath());
                        }
                        result = rr;
                    });
                    return false;
                }
            }
            return true;
        }

        @Override public boolean usable() {
            FabricNavigationService.Result r = result;
            return !cancelled && epoch == GLOBAL_EPOCH.get() && r != null && r.usable();
        }
        @Override public Path path() { FabricNavigationService.Result r = result; return r == null ? null : r.path(); }
        @Override public String note() { FabricNavigationService.Result r = result; return r == null ? "" : r.note(); }
        @Override public RegionVersion version() { FabricNavigationService.Result r = result; return r == null ? null : r.regionVersion(); }
        @Override public TimedPath timedPath() { FabricNavigationService.Result r = result; return r == null ? null : r.timedPath(); }
        @Override public long dynamicRevision() { FabricNavigationService.Result r = result; return r == null ? -1 : r.dynamicRevision(); }
        @Override public long revision() { FabricNavigationService.Result r = result; return r == null ? 0 : r.snapshotRevision(); }
        @Override public void cancel() {
            cancelled = true;
            CompletableFuture<FabricNavigationService.Result> f = future;
            if (f != null) f.cancel(true);
            // Only cancel the shared coordinator request when this handle is still the active
            // recovery plan; cancelling an older handle must not kill a newer request.
            if (activePlan == this) {
                activePlan = null;
                service.cancelActive();
            }
        }
    }

    private FabricWorldSnapshotService snapshotService(RecoverySession.SnapshotSession snap) {
        if (snap instanceof SnapshotHolder h) return h.service();
        return null;
    }

    /** Internal holder so the snapshot session can expose its FabricWorldSnapshotService. */
    interface SnapshotHolder { FabricWorldSnapshotService service(); }

    /** Abort from outside (stop/takeover/world switch/disconnect): no input, old work invalid. */
    public void abort(String reason) {
        session.abort(reason);
        if (activePlan != null) activePlan.cancel();
        activePlan = null;
        if (activeSnapshot != null) activeSnapshot.cancel();
        activeSnapshot = null;
        sessionEpoch = GLOBAL_EPOCH.incrementAndGet();
        service.cancelActive();
        lastNote = reason;
    }
}
