package io.geopath3d.fabric;

import io.geopath3d.planning.SearchBudget;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.ObservationResult;
import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.runtime.EntityObservation;
import java.util.List;

import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * PHASE-18: Fabric binding of the Minecraft-free {@link NavigationCoordinator}.
 *
 * Thread boundaries:
 *  - Client thread: reads ClientWorld (incremental slices), captures player state/ShapeContext,
 *    and performs the final acceptResult gate.
 *  - Worker thread: pure GeoPath3D computation on an immutable snapshot; never touches ClientWorld.
 */
public final class FabricNavigationService {
    public record Result(long requestId, NavigationCoordinator.Status status, io.geopath3d.path.Path path,
                         String note, long snapshotRevision, long expandedNodes, long elapsedNanos,
                         boolean geometryValid, boolean coverageComplete,
                         io.geopath3d.runtime.RegionVersion regionVersion,
                         long dynamicRevision, long planStartTick, long predictionWindowEnd,
                         io.geopath3d.runtime.TimedPath timedPath) {
        public boolean usable() { return status == NavigationCoordinator.Status.USABLE; }

        /** Compatibility constructor: legacy results carry no dynamic schedule. */
        public Result(long requestId, NavigationCoordinator.Status status, io.geopath3d.path.Path path,
                      String note, long snapshotRevision, long expandedNodes, long elapsedNanos,
                      boolean geometryValid, boolean coverageComplete,
                      io.geopath3d.runtime.RegionVersion regionVersion) {
            this(requestId, status, path, note, snapshotRevision, expandedNodes, elapsedNanos,
                    geometryValid, coverageComplete, regionVersion, -1, -1, -1, null);
        }
    }

    /** PHASE-22: request mode. PHYSICS_ACTIONS_REQUIRED never degrades to straight-line paths. */
    public enum Mode { GEOMETRIC_ONLY, PHYSICS_ACTIONS_REQUIRED }

    private final ExecutorService executor = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "geopath3d-planner");
        t.setDaemon(true);
        return t;
    });
    private final NavigationCoordinator coordinator = new NavigationCoordinator(executor);
    private volatile FabricWorldStateSource source;
    private volatile ClientWorld boundWorld;
    private volatile ClientPlayerEntity lastPlayer;
    private volatile String dimension;
    private volatile long lastSnapshotRevision = Long.MIN_VALUE;
    // PHASE-26: dynamic entity observation source shared with execution (client thread).
    private volatile FabricEntityObservationSource entitySource;
    private volatile List<EntityObservation> lastDynamicObservations = List.of();
    private volatile ObservationResult lastObservationResult = ObservationResult.notInitialized();
    private volatile long lastDynamicRevision = DynamicRevision.current();
    private volatile long lastDynamicObservedTick = -1;
    private volatile long lastDynamicPlanStartTick = -1;
    private volatile long lastDynamicWindowEnd = -1;
    private volatile io.geopath3d.runtime.TimedPath lastDynamicTimedPath;
    private volatile String dynamicRejectReason = null;

    /** Client thread: registers the observation source used by normal (and recovery) planning. */
    public void setEntityObservationSource(FabricEntityObservationSource src) { this.entitySource = src; }
    public FabricEntityObservationSource entityObservationSource() { return entitySource; }
    public List<EntityObservation> lastDynamicObservations() { return lastDynamicObservations; }
    public ObservationResult lastObservationResult() { return lastObservationResult; }
    public long lastDynamicRevision() { return lastDynamicRevision; }
    public String lastDynamicRejectReason() { return dynamicRejectReason; }

    public long newRequestId() { return coordinator.newRequestId(); }

    /** Client thread: prepares an incremental snapshot service for a region. */
    public FabricWorldSnapshotService startCollection(FabricWorldStateSource source,
                                                      int minX, int minY, int minZ,
                                                      int maxX, int maxY, int maxZ,
                                                      double gridResolution, int blocksPerSlice,
                                                      ClientPlayerEntity player) {
        if (source == null || player == null) throw new IllegalArgumentException("source and player required");
        this.source = source;
        this.boundWorld = source.world();
        this.lastPlayer = player;
        this.dimension = String.valueOf(source.world().getRegistryKey());
        coordinator.bindWorld(source.world(), this.dimension);
        FabricWorldSnapshotService svc = new FabricWorldSnapshotService(source, minX, minY, minZ,
                maxX, maxY, maxZ, gridResolution, blocksPerSlice);
        svc.setPlayerContext(player);
        return svc;
    }

    /**
     * Legacy submit: keeps the Phase-21 compatible behaviour (action model when the live motion
     * parameters can be read, geometric fallback otherwise). Callers that require the action
     * model must use {@link #submitRequired}.
     */
    public CompletableFuture<Result> submit(FabricWorldSnapshotService collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget) {
        return submit(collected, player, goal, gridResolution, budget, null);
    }

    /** Client thread: explicit mode. GEOMETRIC_ONLY never reads action parameters. */
    public CompletableFuture<Result> submit(FabricWorldSnapshotService collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget, Mode mode) {
        if (mode == Mode.GEOMETRIC_ONLY) return submitInternal(collected, player, goal, gridResolution, budget, null);
        if (mode == Mode.PHYSICS_ACTIONS_REQUIRED) {
            MotionRead read = readMotion();
            if (!read.ok()) return rejectedMotion(read.reason());
            return submitInternal(collected, player, goal, gridResolution, budget, read.motion());
        }
        return submitInternal(collected, player, goal, gridResolution, budget, readMotionOrNull());
    }

    /**
     * PHASE-22: requires the real action model. Any missing/unreadable required parameter is a
     * REJECTED result naming the parameter; the request is never silently downgraded to a
     * straight-line path.
     */
    public CompletableFuture<Result> submitRequired(FabricWorldSnapshotService collected,
                                                    PlayerState player, Vector3 goal,
                                                    double gridResolution, SearchBudget budget) {
        return submit(collected, player, goal, gridResolution, budget, Mode.PHYSICS_ACTIONS_REQUIRED);
    }

    private record MotionRead(io.geopath3d.action.MotionParameters motion, String reason) {
        boolean ok() { return motion != null; }
    }

    /** Client thread: reads the real action parameters, capturing the exact failure reason. */
    private MotionRead readMotion() {
        ClientPlayerEntity live = lastPlayer;
        ClientWorld world = boundWorld;
        if (live == null || world == null)
            return new MotionRead(null, "required physics parameter source unavailable: player/world not bound");
        try {
            io.geopath3d.action.MotionParameters motion = MinecraftMotionParameters.fromPlayer(live, world);
            if (motion == null) return new MotionRead(null, "required physics parameters unavailable: reader returned null");
            // verify every required parameter is finite and in range
            if (!Double.isFinite(motion.gravity()) || !Double.isFinite(motion.jumpVelocity())
                    || !Double.isFinite(motion.groundSlipperiness()) || !Double.isFinite(motion.stepHeight()))
                return new MotionRead(null, "required physics parameters invalid (non-finite): gravity/jumpVelocity/slipperiness/stepHeight");
            return new MotionRead(motion, null);
        } catch (RuntimeException e) {
            return new MotionRead(null, "required physics parameters unavailable: " + e.getClass().getSimpleName()
                    + ": " + e.getMessage());
        }
    }

    private io.geopath3d.action.MotionParameters readMotionOrNull() {
        MotionRead read = readMotion();
        return read.ok() ? read.motion() : null;
    }

    private static CompletableFuture<Result> rejectedMotion(String reason) {
        return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                null, reason, 0, 0, 0, false, false, null));
    }

    /**
     * PHASE-26 P0-3: dynamic-aware planning for the NORMAL navigation entry. Client thread:
     * reads the current dynamic observations (through the registered source) and submits the
     * request to the coordinator's dynamic time-expanded branch. When observations are missing,
     * failed, expired or the source is not initialized the request is REJECTED with an explicit
     * reason — it never silently degrades to "no dynamic obstacles".
     */
    public CompletableFuture<Result> submitDynamic(FabricWorldSnapshotService collected,
                                                   PlayerState player, Vector3 goal,
                                                   double gridResolution, SearchBudget budget,
                                                   ClientWorld world, long nowTick) {
        if (collected == null || player == null || goal == null || world == null)
            throw new IllegalArgumentException("collected snapshot, player, goal and world required");
        ObservationResult obs;
        FabricEntityObservationSource src = entitySource;
        if (src == null) {
            dynamicRejectReason = "dynamic observation source not initialized";
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                    null, dynamicRejectReason, 0, 0, 0, false, false, null));
        }
        try {
            var box = player.box();
            AABB roi = AABB.of(box.minX() - 8, box.minY() - 6, box.minZ() - 8,
                    box.maxX() + 12, box.maxY() + 8, box.maxZ() + 12);
            obs = src.observeResult(world, nowTick, roi);
        } catch (RuntimeException ex) {
            dynamicRejectReason = "dynamic observation failed: " + ex;
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                    null, dynamicRejectReason, 0, 0, 0, false, false, null));
        }
        lastObservationResult = obs;
        if (!obs.usableForPlanning()) {
            dynamicRejectReason = "dynamic observation unavailable: " + obs.status() + " (" + obs.reason() + ")";
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                    null, dynamicRejectReason, 0, 0, 0, false, false, null));
        }
        lastDynamicObservations = obs.observations();
        lastDynamicRevision = obs.revision();
        lastDynamicObservedTick = obs.observedTick();
        String dim = String.valueOf(world.getRegistryKey());
        List<io.geopath3d.dynamic.DynamicObstacle> obstacles =
                DynamicAdapter.obstacles(obs.observations(), world, dim, obs.observedTick());
        MotionRead read = readMotion();
        if (!read.ok()) return rejectedMotion(read.reason());
        dynamicRejectReason = null;
        long planStart = obs.observedTick();
        long windowEnd = obs.observedTick() + Math.max(80, src.horizonTicks());
        lastDynamicPlanStartTick = planStart;
        lastDynamicWindowEnd = windowEnd;
        return coordinator.submit(collected.collectorForSubmit(), player, goal, gridResolution, budget,
                        read.motion(), obstacles, planStart, windowEnd)
                .thenApply(r -> new Result(r.requestId(), r.status(), r.path(), r.note(),
                        r.snapshotRevision(), r.expandedNodes(), r.elapsedNanos(),
                        r.geometryValid(), r.coverageComplete(), r.regionVersion(),
                        r.dynamicRevision(), planStart, windowEnd,
                        r.timedPath() != null ? r.timedPath() : lastDynamicTimedPath));
    }

    private CompletableFuture<Result> submitInternal(FabricWorldSnapshotService collected,
                                                     PlayerState player, Vector3 goal,
                                                     double gridResolution, SearchBudget budget,
                                                     io.geopath3d.action.MotionParameters motion) {
        if (collected == null || player == null || goal == null)
            throw new IllegalArgumentException("collected snapshot, player and goal required");
        if (!collected.isComplete())
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.INCOMPLETE,
                    null, "snapshot collection incomplete; not planning", 0, 0, 0, false, false, null));
        if (!collected.isConsistent())
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.INCOMPLETE,
                    null, "snapshot inconsistent (" + collected.inconsistency() + "); not planning",
                    0, 0, 0, false, false, null));
        if (!player.groundNavigationEligible())
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                    null, "player state not eligible for ground navigation", 0, 0, 0, false, false, null));
        lastSnapshotRevision = collected.contentRevision();
        return coordinator.submit(collected.collectorForSubmit(), player, goal, gridResolution, budget, motion)
                .thenApply(r -> new Result(r.requestId(), r.status(), r.path(), r.note(),
                        r.snapshotRevision(), r.expandedNodes(), r.elapsedNanos(),
                        r.geometryValid(), r.coverageComplete(), r.regionVersion()));
    }

    /** Client thread: final consistency gate before a result may be shown/used. */
    /** Client thread: captures the CURRENT live region version for the final gate. */
    public io.geopath3d.runtime.RegionVersion currentRegionVersion(FabricWorldSnapshotService collected) {
        if (collected == null) return null;
        return collected.currentRegionVersion();
    }

    /** Client thread: final gate using a CURRENT RegionVersion (not the old snapshot revision). */
    public Result acceptResult(Result res, ClientWorld currentWorld, PlayerState currentPlayer,
                               io.geopath3d.runtime.RegionVersion currentRegionVersion,
                               String currentDimension) {
        if (res == null) return null;
        io.geopath3d.runtime.RegionVersion snapshotToken = res.regionVersion();
        io.geopath3d.runtime.RegionVersion currentToken = currentRegionVersion;
        // PHASE-19: scope the planning gate to the chunks the planned path crosses. A chunk load
        // or edit elsewhere in the collected region must not invalidate an unrelated path.
        if (snapshotToken != null && currentToken != null && res.path() != null) {
            var keys = io.geopath3d.runtime.RegionVersion.pathChunkKeys(res.path().waypoints(), 1.0);
            snapshotToken = snapshotToken.subset(keys);
            currentToken = currentToken.subset(keys);
        }
        // PHASE-27: the dynamic revision recorded in the result must survive the wrap and be
        // checked by the dual-gate coordinator overload together with the static RegionVersion.
        var r = coordinator.acceptResult(new NavigationCoordinator.Result(res.requestId(), res.status(),
                        res.path(), res.note(), res.snapshotRevision(), res.expandedNodes(),
                        res.elapsedNanos(), res.geometryValid(), res.coverageComplete(), snapshotToken,
                        res.dynamicRevision()),
                currentWorld, currentPlayer, currentToken, currentDimension,
                io.geopath3d.runtime.DynamicRevision.current());
        return new Result(r.requestId(), r.status(), r.path(), r.note(), r.snapshotRevision(),
                r.expandedNodes(), r.elapsedNanos(), r.geometryValid(), r.coverageComplete(), r.regionVersion(),
                r.dynamicRevision(), res.planStartTick(), res.predictionWindowEnd(), res.timedPath());
    }

    /** PHASE-27: dual-gate accept with an explicit current dynamic revision. */
    public Result acceptResult(Result res, ClientWorld currentWorld, PlayerState currentPlayer,
                               io.geopath3d.runtime.RegionVersion currentRegionVersion,
                               String currentDimension, long currentDynamicRevision) {
        if (res == null) return null;
        io.geopath3d.runtime.RegionVersion snapshotToken = res.regionVersion();
        io.geopath3d.runtime.RegionVersion currentToken = currentRegionVersion;
        if (snapshotToken != null && currentToken != null && res.path() != null) {
            var keys = io.geopath3d.runtime.RegionVersion.pathChunkKeys(res.path().waypoints(), 1.0);
            snapshotToken = snapshotToken.subset(keys);
            currentToken = currentToken.subset(keys);
        }
        var r = coordinator.acceptResult(new NavigationCoordinator.Result(res.requestId(), res.status(),
                        res.path(), res.note(), res.snapshotRevision(), res.expandedNodes(),
                        res.elapsedNanos(), res.geometryValid(), res.coverageComplete(), snapshotToken,
                        res.dynamicRevision()),
                currentWorld, currentPlayer, currentToken, currentDimension, currentDynamicRevision);
        return new Result(r.requestId(), r.status(), r.path(), r.note(), r.snapshotRevision(),
                r.expandedNodes(), r.elapsedNanos(), r.geometryValid(), r.coverageComplete(), r.regionVersion(),
                r.dynamicRevision(), res.planStartTick(), res.predictionWindowEnd(), res.timedPath());
    }

    /** Legacy overload: passes the result's own token as "current" only when explicitly asked. */
    public Result acceptResult(Result res, ClientWorld currentWorld, PlayerState currentPlayer,
                               long currentSnapshotRevision, String currentDimension) {
        if (res == null) return null;
        var r = coordinator.acceptResult(new NavigationCoordinator.Result(res.requestId(), res.status(),
                        res.path(), res.note(), res.snapshotRevision(), res.expandedNodes(),
                        res.elapsedNanos(), res.geometryValid(), res.coverageComplete(), res.regionVersion()),
                currentWorld, currentPlayer, currentSnapshotRevision, currentDimension);
        return new Result(r.requestId(), r.status(), r.path(), r.note(), r.snapshotRevision(),
                r.expandedNodes(), r.elapsedNanos(), r.geometryValid(), r.coverageComplete(), r.regionVersion());
    }

    public void setDynamicMaxExpansions(int v) { coordinator.setDynamicMaxExpansions(v); }
    public void cancelActive() { coordinator.cancelActive(); }
    public Result lastResult() {
        var r = coordinator.lastResult();
        return r == null ? null : new Result(r.requestId(), r.status(), r.path(), r.note(),
                r.snapshotRevision(), r.expandedNodes(), r.elapsedNanos(), r.geometryValid(),
                r.coverageComplete(), r.regionVersion(), r.dynamicRevision(),
                lastDynamicPlanStartTick, lastDynamicWindowEnd, lastDynamicTimedPath);
    }
    public long lastDynamicObservedTick() { return lastDynamicObservedTick; }
    /** PHASE-33: prediction window end of the most recent dynamic submission (diagnostics). */
    public long lastDynamicWindowEnd() { return lastDynamicWindowEnd; }
    public long lastSnapshotRevision() { return lastSnapshotRevision; }
    public ClientWorld boundWorld() { return boundWorld; }
    public String dimension() { return dimension; }
    public void shutdown() { coordinator.cancelActive(); executor.shutdownNow(); }
}
