package io.geopath3d.runtime;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executor;
import java.util.concurrent.atomic.AtomicLong;

/**
 * PHASE-18: Minecraft-free async navigation coordinator.
 *
 * It owns the request lifecycle (ids, cancellation of superseded requests, stale-result gating)
 * and runs pure GeoPath3D computation on an immutable snapshot via the supplied executor. The
 * caller (Fabric adapter) supplies the executor, the world token/dimension and a client-thread
 * gate check; nothing here touches a live game world.
 *
 * A result is USABLE only if:
 *  - the request is still the newest one (a newer request supersedes older results);
 *  - the worker's independent validator passed;
 *  - the player's real collision box swept along every segment is fully covered;
 *  - the client-side final gate (world identity, dimension, player position, snapshot revision)
 *    still matches.
 */
public final class NavigationCoordinator {
    public record Request(long id, Vector3 start, Vector3 goal,
                          int minX, int minY, int minZ, int maxX, int maxY, int maxZ,
                          double gridResolution, SearchBudget budget) {}

    public enum Status { USABLE, REJECTED, CANCELLED, STALE, INCOMPLETE }

    public record Result(long requestId, Status status, Path path, String note,
                         long snapshotRevision, long expandedNodes, long elapsedNanos,
                         boolean geometryValid, boolean coverageComplete,
                         RegionVersion regionVersion, long dynamicRevision,
                         TimedPath timedPath, long planStartTick, long predictionWindowEnd) {
        public Result(long requestId, Status status, Path path, String note,
                      long snapshotRevision, long expandedNodes, long elapsedNanos,
                      boolean geometryValid, boolean coverageComplete) {
            this(requestId, status, path, note, snapshotRevision, expandedNodes, elapsedNanos,
                    geometryValid, coverageComplete, null, -1, null, -1, -1);
        }
        public Result(long requestId, Status status, Path path, String note,
                      long snapshotRevision, long expandedNodes, long elapsedNanos,
                      boolean geometryValid, boolean coverageComplete,
                      RegionVersion regionVersion, long dynamicRevision) {
            this(requestId, status, path, note, snapshotRevision, expandedNodes, elapsedNanos,
                    geometryValid, coverageComplete, regionVersion, dynamicRevision, null, -1, -1);
        }
        public Result(long requestId, Status status, Path path, String note,
                      long snapshotRevision, long expandedNodes, long elapsedNanos,
                      boolean geometryValid, boolean coverageComplete,
                      RegionVersion regionVersion) {
            this(requestId, status, path, note, snapshotRevision, expandedNodes, elapsedNanos,
                    geometryValid, coverageComplete, regionVersion, -1);
        }
        public boolean usable() { return status == Status.USABLE; }
        public Result withDynamicRevision(long revision) {
            return new Result(requestId, status, path, note, snapshotRevision, expandedNodes, elapsedNanos,
                    geometryValid, coverageComplete, regionVersion, revision, timedPath, planStartTick, predictionWindowEnd);
        }
    }

    private final Executor executor;
    private final AtomicLong nextId = new AtomicLong(1);
    private volatile Request active;
    private volatile CancellationToken activeCancel;
    private volatile Result lastResult;
    private volatile Object boundWorldToken;
    private volatile String boundDimension;

    public NavigationCoordinator(Executor executor) {
        if (executor == null) throw new IllegalArgumentException("executor required");
        this.executor = executor;
    }

    public long newRequestId() { return nextId.getAndIncrement(); }

    /** Binds the current world token/dimension; a different binding makes older results stale. */
    public void bindWorld(Object worldToken, String dimension) {
        this.boundWorldToken = worldToken;
        this.boundDimension = dimension;
    }

    public Object boundWorldToken() { return boundWorldToken; }
    public String boundDimension() { return boundDimension; }

    /** Submits planning on a COMPLETED snapshot; cancels any previous request. */
    public CompletableFuture<Result> submit(IncrementalSnapshotCollector collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget) {
        return submit(collected, player, goal, gridResolution, budget, null);
    }

    /**
     * PHASE-21: same as {@link #submit(IncrementalSnapshotCollector, PlayerState, Vector3,
     * double, SearchBudget)} with caller-supplied per-tick motion parameters. When motion is
     * null the planner keeps the earlier straight-line behaviour; when present the planner uses
     * the unified action model (WALK/STEP_UP/STEP_DOWN/JUMP/FALL) with validated trajectories.
     */
    public CompletableFuture<Result> submit(IncrementalSnapshotCollector collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget,
                                            io.geopath3d.action.MotionParameters motion) {
        if (collected == null || player == null || goal == null)
            throw new IllegalArgumentException("collected snapshot, player and goal required");
        if (!collected.isComplete())
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot collection incomplete; not planning", 0, 0, 0, false, false));
        if (!collected.isConsistent())
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot inconsistent (" + collected.inconsistency() + "); not planning",
                    0, 0, 0, false, false));
        if (collected.completedVersion() == null)
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot version not confirmed; not planning", 0, 0, 0, false, false));
        if (!player.groundNavigationEligible())
            return CompletableFuture.completedFuture(new Result(0, Status.REJECTED, null,
                    "player state not eligible for ground navigation", 0, 0, 0, false, false));
        long id = newRequestId();
        Request req = new Request(id, player.feet(), goal,
                collected.minX(), collected.minY(), collected.minZ(),
                collected.maxX(), collected.maxY(), collected.maxZ(), gridResolution, budget);
        cancelActive();
        CancellationToken token = new CancellationToken();
        active = req;
        activeCancel = token;
        RegionVersion versionToken = collected.completedVersion();
        IncrementalSnapshotCollector.SnapshotResult snap = collected.build();
        EnvironmentSnapshot env = withUnknownBlockers(snap.snapshot(), snap.coverage());
        // PHASE-22: when the snapshot carries per-position surface properties, the action model
        // queries them per tick and requires them (unknown material rejects the action).
        io.geopath3d.action.EnvironmentMotionQuery envQuery = motion != null && env.hasSurfaceProperties()
                ? new io.geopath3d.action.SnapshotMotionQuery(env) : null;
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player, motion, envQuery,
                motion != null && env.hasSurfaceProperties());
        Object worldToken = collected.worldToken();
        String dim = collected.dimension();
        long revision = snap.revision();

        return CompletableFuture.supplyAsync(() -> {
            if (token.isCancelled()) return new Result(id, Status.CANCELLED, null, "cancelled", revision, 0, 0, false, false, versionToken);
            long t0 = System.nanoTime();
            GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
            var grid = GridSpec.uniform(new Vector3(req.minX(), req.minY(), req.minZ()), gridResolution, snap.result().loadedBounds());
            PlannerRequest pr = engine.request().start(req.start()).goal(req.goal()).profile(profile)
                    .environment(env).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                    .budget(req.budget() == null ? SearchBudget.unlimited() : req.budget())
                    .cancellation(token).build();
            PathResult plan = engine.plan(pr);
            long elapsed = System.nanoTime() - t0;
            long expanded = plan.statistics() == null ? 0 : plan.statistics().expandedNodes();
            if (token.isCancelled() || active == null || active.id() != id)
                return new Result(id, Status.CANCELLED, null, "superseded/cancelled", revision, expanded, elapsed, false, false, versionToken);
            if (!plan.success())
                return new Result(id, Status.REJECTED, null, "planning failed: " + plan.status(),
                        revision, expanded, elapsed, false, false, versionToken);
            Path path = plan.path();
            PathValidator validator = new PathValidator(new io.geopath3d.environment.CollisionWorld(env),
                    new io.geopath3d.collision.ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING);
            ValidationResult vr = validator.validate(path);
            boolean cov = coverageComplete(profile, path, snap.coverage());
            boolean ok = vr.valid() && plan.solutionValidated() && cov;
            return new Result(id, ok ? Status.USABLE : Status.REJECTED, path,
                    "validator.valid=" + vr.valid() + " coverage=" + cov,
                    revision, expanded, elapsed, vr.valid(), cov, versionToken);
        }, executor).thenApply(res -> {
            if (res.requestId() == id && active != null && active.id() == id) lastResult = res;
            return res;
        });
    }

    /**
     * PHASE-26: dynamic-aware submit. When {@code obstacles} is non-null the request is planned
     * with the time-expanded dynamic planner (real action macros, absolute tick axis, safe WAIT);
     * an empty list means "dynamic observations were successfully collected and there are no
     * entities", whereas {@code null} keeps the legacy static planner. An UNKNOWN/EXPIRED
     * obstacle never degrades to static: the dynamic planner rejects edges it cannot prove.
     */
    public CompletableFuture<Result> submit(IncrementalSnapshotCollector collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget,
                                            io.geopath3d.action.MotionParameters motion,
                                            List<DynamicObstacle> obstacles, long startTick,
                                            long predictionWindowEnd) {
        if (collected == null || player == null || goal == null)
            throw new IllegalArgumentException("collected snapshot, player and goal required");
        if (!collected.isComplete())
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot collection incomplete; not planning", 0, 0, 0, false, false));
        if (!collected.isConsistent())
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot inconsistent (" + collected.inconsistency() + "); not planning",
                    0, 0, 0, false, false));
        if (collected.completedVersion() == null)
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot version not confirmed; not planning", 0, 0, 0, false, false));
        if (!player.groundNavigationEligible())
            return CompletableFuture.completedFuture(new Result(0, Status.REJECTED, null,
                    "player state not eligible for ground navigation", 0, 0, 0, false, false));
        if (obstacles == null)
            return submit(collected, player, goal, gridResolution, budget, motion);
        long id = newRequestId();
        Request req = new Request(id, player.feet(), goal,
                collected.minX(), collected.minY(), collected.minZ(),
                collected.maxX(), collected.maxY(), collected.maxZ(), gridResolution, budget);
        cancelActive();
        CancellationToken token = new CancellationToken();
        active = req;
        activeCancel = token;
        RegionVersion versionToken = collected.completedVersion();
        IncrementalSnapshotCollector.SnapshotResult snap = collected.build();
        EnvironmentSnapshot env = withUnknownBlockers(snap.snapshot(), snap.coverage());
        io.geopath3d.action.EnvironmentMotionQuery envQuery = motion != null && env.hasSurfaceProperties()
                ? new io.geopath3d.action.SnapshotMotionQuery(env) : null;
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player, motion, envQuery,
                motion != null && env.hasSurfaceProperties());
        Object worldToken = collected.worldToken();
        long revision = snap.revision();
        long dynRevAtStart = DynamicRevision.current();
        return CompletableFuture.supplyAsync(() -> {
            if (token.isCancelled()) return new Result(id, Status.CANCELLED, null, "cancelled", revision, 0, 0, false, false, versionToken);
            long t0 = System.nanoTime();
            if (motion == null || !env.hasSurfaceProperties())
                return new Result(id, Status.REJECTED, null,
                        "dynamic planning requires real motion parameters and surface properties",
                        revision, 0, 0, false, false, versionToken);
            CollisionWorld world = new CollisionWorld(env);
            var checker = new io.geopath3d.action.ActionMotionChecker(world, profile, true);
            // PHASE-32: runtime dynamic A* now uses the validated compact planner
            // (1e-9 normalized state identity + real coordinates for physics/collision).
            // TemporalActionPlanner remains the differential reference implementation.
            var cfg = new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                    dynamicMaxExpansions, 60, 5, 0.2, true);
            var planner = new CompactTemporalActionPlanner(checker, profile, env, cfg);
            // PHASE-35: stop a superseded plan early so it does not keep the (single-threaded)
            // planner executor busy after the request was cancelled by a newer submit.
            var plan = planner.plan(req.start(), req.goal(), startTick, obstacles, predictionWindowEnd,
                    token::isCancelled);
            long elapsed = System.nanoTime() - t0;
            if (token.isCancelled() || active == null || active.id() != id)
                return new Result(id, Status.CANCELLED, null, "superseded/cancelled", revision, 0, elapsed, false, false, versionToken);
            if (!plan.success())
                return new Result(id, Status.REJECTED, null, "dynamic planning failed: " + plan.reason(),
                        revision, plan.stats().expanded(), elapsed, false, false, versionToken);
            Path path = plan.path();
            boolean cov = coverageComplete(profile, path, snap.coverage());
            PathValidator validator = new PathValidator(world, new io.geopath3d.collision.ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING);
            ValidationResult vr = validator.validate(path);
            boolean ok = vr.valid() && cov;
            // PHASE-26: publish gate — if the dynamic revision changed while the worker planned,
            // the result is STALE (the observations it was planned against are gone).
            if (DynamicRevision.current() != dynRevAtStart)
                return new Result(id, Status.STALE, null,
                        "dynamic revision changed during planning (start=" + dynRevAtStart
                                + " now=" + DynamicRevision.current() + ")",
                        revision, plan.stats().expanded(), elapsed, false, false, versionToken, dynRevAtStart,
                        null, startTick, predictionWindowEnd);
            return new Result(id, ok ? Status.USABLE : Status.REJECTED, path,
                    "dynamic planner arrival=" + plan.arrivalTick() + " expanded=" + plan.stats().expanded()
                            + " wait=" + plan.stats().waitTransitions() + " validator.valid=" + vr.valid() + " coverage=" + cov,
                    revision, plan.stats().expanded(), elapsed, vr.valid(), cov, versionToken, dynRevAtStart,
                    plan.timedPath(), startTick, predictionWindowEnd);
        }, executor).thenApply(res -> {
            if (res.requestId() == id && active != null && active.id() == id) lastResult = res;
            return res;
        });
    }

    /**
     * Final client-side consistency gate. Must be called with the CURRENT world token, dimension,
     * player state and latest snapshot revision.
     */
    /**
     * PHASE-19: Result carries the RegionVersion token captured when its snapshot completed.
     * The final gate must be called with the CURRENT world token, dimension, player state and
     * a CURRENT RegionVersion captured from the live world (not the old snapshot revision).
     * When versions are unreliable or the current token is missing, the result is rejected as
     * STALE: we never assume the world did not change.
     */
    public Result acceptResult(Result res, Object currentWorldToken, PlayerState currentPlayer,
                               RegionVersion currentRegionVersion, String currentDimension) {
        if (res == null) return null;
        Request req = active;
        if (req == null || req.id() != res.requestId())
            return stale(res, "a newer request replaced this result");
        if (currentWorldToken == null || currentWorldToken != boundWorldToken)
            return stale(res, "world changed during planning");
        if (boundDimension == null || !boundDimension.equals(currentDimension))
            return stale(res, "dimension changed during planning");
        if (currentPlayer == null || !currentPlayer.groundNavigationEligible())
            return stale(res, "player state changed");
        if (currentPlayer.feet().distance(req.start()) > 0.5)
            return stale(res, "player moved during planning");
        if (currentRegionVersion == null)
            return stale(res, "current region version unavailable; cannot prove consistency");
        RegionVersion snapshotVersion = res.regionVersion();
        if (snapshotVersion == null)
            return stale(res, "result has no region version token");
        if (!snapshotVersion.reliable() || !currentRegionVersion.reliable())
            return stale(res, "chunk versions unreliable; cannot prove consistency");
        if (!snapshotVersion.matches(currentRegionVersion))
            return stale(res, "live region version changed during planning");
        return res;
    }

    /**
     * PHASE-26: final gate with the dynamic revision. The static RegionVersion AND the dynamic
     * revision must both still be valid at publish time. A result planned against a dynamic
     * revision that has since changed is STALE (dynamic observations moved on).
     */
    public Result acceptResult(Result res, Object currentWorldToken, PlayerState currentPlayer,
                               RegionVersion currentRegionVersion, String currentDimension,
                               long currentDynamicRevision) {
        Result base = acceptResult(res, currentWorldToken, currentPlayer, currentRegionVersion, currentDimension);
        if (base == null || !base.usable()) return base;
        if (res.dynamicRevision() >= 0 && res.dynamicRevision() != currentDynamicRevision)
            return stale(res, "dynamic revision changed during planning (planned=" + res.dynamicRevision()
                    + " current=" + currentDynamicRevision + ")");
        return base.withDynamicRevision(res.dynamicRevision());
    }

    /** Backward-compatible overload used by older callers/tests: requires snapshot revision match. */
    public Result acceptResult(Result res, Object currentWorldToken, PlayerState currentPlayer,
                               long currentSnapshotRevision, String currentDimension) {
        if (res == null) return null;
        if (res.regionVersion() != null) {
            Result versioned = acceptResult(res, currentWorldToken, currentPlayer, res.regionVersion(), currentDimension);
            if (!versioned.usable()) return versioned;
            if (currentSnapshotRevision != res.snapshotRevision())
                return stale(res, "snapshot changed during planning");
            return versioned;
        }
        Request req = active;
        if (req == null || req.id() != res.requestId())
            return stale(res, "a newer request replaced this result");
        if (currentWorldToken == null || currentWorldToken != boundWorldToken)
            return stale(res, "world changed during planning");
        if (boundDimension == null || !boundDimension.equals(currentDimension))
            return stale(res, "dimension changed during planning");
        if (currentPlayer == null || !currentPlayer.groundNavigationEligible())
            return stale(res, "player state changed");
        if (currentPlayer.feet().distance(req.start()) > 0.5)
            return stale(res, "player moved during planning");
        if (currentSnapshotRevision != res.snapshotRevision())
            return stale(res, "snapshot changed during planning");
        return res;
    }

    private static Result stale(Result res, String note) {
        return new Result(res.requestId(), Status.STALE, null, note, res.snapshotRevision(),
                res.expandedNodes(), res.elapsedNanos(), false, false, res.regionVersion(), res.dynamicRevision(),
                res.timedPath(), res.planStartTick(), res.predictionWindowEnd());
    }

    /** PHASE-27: expansion budget for the dynamic time-expanded branch (default 12000). */
    private volatile int dynamicMaxExpansions = 12000;
    public void setDynamicMaxExpansions(int v) { if (v < 100) throw new IllegalArgumentException("too small"); dynamicMaxExpansions = v; }
    public int dynamicMaxExpansions() { return dynamicMaxExpansions; }

    public void cancelActive() {
        CancellationToken t = activeCancel;
        if (t != null) t.cancel();
        active = null;
        activeCancel = null;
    }

    public Result lastResult() { return lastResult; }
    public Request activeRequest() { return active; }

    private static boolean coverageComplete(MovementProfile profile, Path path, ChunkCoverage coverage) {
        var shape = profile.collisionShape();
        List<Vector3> pts = path.waypoints();
        for (int i = 0; i + 1 < pts.size(); i++) {
            AABB a = shape.worldBounds(Transform3D.translation(pts.get(i)));
            AABB b = shape.worldBounds(Transform3D.translation(pts.get(i + 1)));
            if (!coverage.coversSwept(a, b)) return false;
        }
        return true;
    }

    private static EnvironmentSnapshot withUnknownBlockers(EnvironmentSnapshot base, ChunkCoverage coverage) {
        if (coverage.fullyLoaded()) return base;
        List<CollisionObject> objects = new ArrayList<>(base.objects());
        long id = 1_000_000_000L;
        for (Map.Entry<ChunkKey, WorldStateSource.ChunkState> e : coverage.chunkStates().entrySet()) {
            if (e.getValue() == WorldStateSource.ChunkState.LOADED) continue;
            ChunkKey ck = e.getKey();
            int x0 = Math.max(ck.x() * 16, coverage.requestMinX());
            int x1 = Math.min(ck.x() * 16 + 16, coverage.requestMaxX() + 1);
            int z0 = Math.max(ck.z() * 16, coverage.requestMinZ());
            int z1 = Math.min(ck.z() * 16 + 16, coverage.requestMaxZ() + 1);
            if (x1 <= x0 || z1 <= z0) continue;
            AABB block = AABB.of(x0, coverage.scanMinY(), z0, x1, coverage.scanMaxY() + 1, z1);
            objects.add(new CollisionObject(id++, new BoxShape(block), Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(base.revision(), objects, base.worldBounds(), base.surfacePropertyMap());
    }
}
