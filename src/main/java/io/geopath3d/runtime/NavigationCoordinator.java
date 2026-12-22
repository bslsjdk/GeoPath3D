package io.geopath3d.runtime;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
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
                         boolean geometryValid, boolean coverageComplete) {
        public boolean usable() { return status == Status.USABLE; }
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
        if (collected == null || player == null || goal == null)
            throw new IllegalArgumentException("collected snapshot, player and goal required");
        if (!collected.isComplete())
            return CompletableFuture.completedFuture(new Result(0, Status.INCOMPLETE, null,
                    "snapshot collection incomplete; not planning", 0, 0, 0, false, false));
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
        IncrementalSnapshotCollector.SnapshotResult snap = collected.build();
        EnvironmentSnapshot env = withUnknownBlockers(snap.snapshot(), snap.coverage());
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player);
        Object worldToken = collected.worldToken();
        String dim = collected.dimension();
        long revision = snap.revision();

        return CompletableFuture.supplyAsync(() -> {
            if (token.isCancelled()) return new Result(id, Status.CANCELLED, null, "cancelled", revision, 0, 0, false, false);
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
                return new Result(id, Status.CANCELLED, null, "superseded/cancelled", revision, expanded, elapsed, false, false);
            if (!plan.success())
                return new Result(id, Status.REJECTED, null, "planning failed: " + plan.status(),
                        revision, expanded, elapsed, false, false);
            Path path = plan.path();
            PathValidator validator = new PathValidator(new io.geopath3d.environment.CollisionWorld(env),
                    new io.geopath3d.collision.ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING);
            ValidationResult vr = validator.validate(path);
            boolean cov = coverageComplete(profile, path, snap.coverage());
            boolean ok = vr.valid() && plan.solutionValidated() && cov;
            return new Result(id, ok ? Status.USABLE : Status.REJECTED, path,
                    "validator.valid=" + vr.valid() + " coverage=" + cov,
                    revision, expanded, elapsed, vr.valid(), cov);
        }, executor).thenApply(res -> {
            if (res.requestId() == id && active != null && active.id() == id) lastResult = res;
            return res;
        });
    }

    /**
     * Final client-side consistency gate. Must be called with the CURRENT world token, dimension,
     * player state and latest snapshot revision.
     */
    public Result acceptResult(Result res, Object currentWorldToken, PlayerState currentPlayer,
                               long currentSnapshotRevision, String currentDimension) {
        if (res == null) return null;
        Request req = active;
        if (req == null || req.id() != res.requestId())
            return new Result(res.requestId(), Status.STALE, null, "a newer request replaced this result",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (currentWorldToken == null || currentWorldToken != boundWorldToken)
            return new Result(res.requestId(), Status.STALE, null, "world changed during planning",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (boundDimension == null || !boundDimension.equals(currentDimension))
            return new Result(res.requestId(), Status.STALE, null, "dimension changed during planning",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (currentPlayer == null || !currentPlayer.groundNavigationEligible())
            return new Result(res.requestId(), Status.STALE, null, "player state changed",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (currentPlayer.feet().distance(req.start()) > 0.5)
            return new Result(res.requestId(), Status.STALE, null, "player moved during planning",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (currentSnapshotRevision != res.snapshotRevision())
            return new Result(res.requestId(), Status.STALE, null, "snapshot changed during planning",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        return res;
    }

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
        return new EnvironmentSnapshot(base.revision(), objects, base.worldBounds());
    }
}
