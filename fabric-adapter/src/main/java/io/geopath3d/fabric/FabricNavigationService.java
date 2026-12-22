package io.geopath3d.fabric;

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
import io.geopath3d.movement.SupportModel;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;
import net.minecraft.block.ShapeContext;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicLong;

/**
 * PHASE-18: async navigation service for the live Fabric client.
 *
 * Thread boundaries:
 *  - Client thread: reads ClientWorld (incremental snapshot slices), captures player state and
 *    ShapeContext, and performs the final revalidation against the latest world snapshot.
 *  - Worker thread: pure GeoPath3D computation on an immutable EnvironmentSnapshot (A*, collision
 *    checks, support index). It NEVER touches ClientWorld or any live game object.
 *
 * Stale-result handling: every request has a monotonically increasing id and a CancellationToken.
 * A new request cancels the previous one. A result is only marked usable if, after the worker
 * finishes, the client thread re-checks world identity, dimension, snapshot revision and player
 * state, revalidates coverage/geometry against the latest snapshot, and the request is still the
 * newest one.
 */
public final class FabricNavigationService {
    public record Request(long id, Vector3 start, Vector3 goal,
                          int minX, int minY, int minZ, int maxX, int maxY, int maxZ,
                          double gridResolution, SearchBudget budget) {}

    public enum Status { PENDING, PLANNING, USABLE, REJECTED, CANCELLED, STALE, INCOMPLETE }

    public record Result(long requestId, Status status, Path path, String note,
                         long snapshotRevision, long expandedNodes, long elapsedNanos,
                         boolean geometryValid, boolean coverageComplete) {
        public boolean usable() { return status == Status.USABLE; }
    }

    private final ExecutorService executor = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "geopath3d-planner");
        t.setDaemon(true);
        return t;
    });
    private final AtomicLong nextId = new AtomicLong(1);
    private volatile Request active;
    private volatile CancellationToken activeCancel;
    private volatile Result lastResult;
    private volatile FabricWorldStateSource source;
    private volatile ClientWorld boundWorld;
    private volatile long worldIdentity;
    private volatile String dimension;
    private volatile long lastSnapshotRevision = Long.MIN_VALUE;

    public long newRequestId() { return nextId.getAndIncrement(); }

    /** Client thread: prepares an incremental snapshot service for a region. */
    public FabricWorldSnapshotService startCollection(FabricWorldStateSource source,
                                                      int minX, int minY, int minZ,
                                                      int maxX, int maxY, int maxZ,
                                                      double gridResolution, int blocksPerSlice,
                                                      ClientPlayerEntity player) {
        if (source == null || player == null) throw new IllegalArgumentException("source and player required");
        this.source = source;
        this.boundWorld = source.world();
        this.worldIdentity = System.identityHashCode(source.world());
        this.dimension = String.valueOf(source.world().getRegistryKey());
        source.setPlayerContext(ShapeContext.of(player));
        return new FabricWorldSnapshotService(source, minX, minY, minZ, maxX, maxY, maxZ,
                gridResolution, blocksPerSlice);
    }

    /** Client thread: starts planning on a completed snapshot; cancels any previous request. */
    public CompletableFuture<Result> submit(FabricWorldSnapshotService collected,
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
        MinecraftWorldSnapshotProvider.Result snap = collected.buildResult();
        EnvironmentSnapshot env = withUnknownBlockers(snap.snapshot(), snap.coverage());
        lastSnapshotRevision = snap.snapshot().revision();
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player);
        long worldId = this.worldIdentity;
        String dim = this.dimension;

        return CompletableFuture.supplyAsync(() -> {
            if (token.isCancelled()) return new Result(id, Status.CANCELLED, null, "cancelled", snap.snapshot().revision(), 0, 0, false, false);
            long t0 = System.nanoTime();
            GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
            var grid = GridSpec.uniform(new Vector3(req.minX(), req.minY(), req.minZ()), gridResolution, snap.loadedBounds());
            PlannerRequest pr = engine.request().start(req.start()).goal(req.goal()).profile(profile)
                    .environment(env).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                    .budget(req.budget() == null ? SearchBudget.unlimited() : req.budget())
                    .cancellation(token).build();
            PathResult plan = engine.plan(pr);
            long elapsed = System.nanoTime() - t0;
            if (token.isCancelled() || active != req || active == null || active.id() != id)
                return new Result(id, Status.CANCELLED, null, "superseded/cancelled", snap.snapshot().revision(),
                        plan.statistics() == null ? 0 : plan.statistics().expandedNodes(), elapsed, false, false);
            if (!plan.success())
                return new Result(id, Status.REJECTED, null, "planning failed: " + plan.status(),
                        snap.snapshot().revision(), plan.statistics() == null ? 0 : plan.statistics().expandedNodes(),
                        elapsed, false, false);
            Path path = plan.path();
            PathValidator validator = new PathValidator(new io.geopath3d.environment.CollisionWorld(env),
                    new io.geopath3d.collision.ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING);
            ValidationResult vr = validator.validate(path);
            boolean cov = coverageComplete(profile, path, snap.coverage());
            boolean ok = vr.valid() && plan.solutionValidated() && cov;
            return new Result(id, ok ? Status.USABLE : Status.REJECTED, path,
                    "validator.valid=" + vr.valid() + " coverage=" + cov,
                    snap.snapshot().revision(), plan.statistics() == null ? 0 : plan.statistics().expandedNodes(),
                    elapsed, vr.valid(), cov);
        }, executor).thenApply(res -> {
            // Completion bookkeeping; final client-thread revalidation is done by acceptResult().
            if (res.requestId() == id && active != null && active.id() == id) lastResult = res;
            return res;
        });
    }

    /**
     * Client thread: final consistency gate before a result may be shown/used.
     * Checks the request is still the newest, the world/dimension are unchanged, the player has
     * not moved, and the snapshot revision still matches the latest collected snapshot.
     */
    public Result acceptResult(Result res, ClientWorld currentWorld, PlayerState currentPlayer,
                               long currentSnapshotRevision, String currentDimension) {
        if (res == null) return null;
        Request req = active;
        if (req == null || req.id() != res.requestId())
            return new Result(res.requestId(), Status.STALE, null, "a newer request replaced this result",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (currentWorld == null || currentWorld != boundWorld)
            return new Result(res.requestId(), Status.STALE, null, "world changed during planning",
                    res.snapshotRevision(), res.expandedNodes(), res.elapsedNanos(), false, false);
        if (!dimension.equals(currentDimension))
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
    public long lastSnapshotRevision() { return lastSnapshotRevision; }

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

    public void shutdown() { cancelActive(); executor.shutdownNow(); }
}
