package io.geopath3d.fabric;

import io.geopath3d.planning.SearchBudget;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;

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
                         boolean geometryValid, boolean coverageComplete) {
        public boolean usable() { return status == NavigationCoordinator.Status.USABLE; }
    }

    private final ExecutorService executor = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "geopath3d-planner");
        t.setDaemon(true);
        return t;
    });
    private final NavigationCoordinator coordinator = new NavigationCoordinator(executor);
    private volatile FabricWorldStateSource source;
    private volatile ClientWorld boundWorld;
    private volatile String dimension;
    private volatile long lastSnapshotRevision = Long.MIN_VALUE;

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
        this.dimension = String.valueOf(source.world().getRegistryKey());
        coordinator.bindWorld(source.world(), this.dimension);
        FabricWorldSnapshotService svc = new FabricWorldSnapshotService(source, minX, minY, minZ,
                maxX, maxY, maxZ, gridResolution, blocksPerSlice);
        svc.setPlayerContext(player);
        return svc;
    }

    /** Client thread: starts planning on a completed snapshot; cancels any previous request. */
    public CompletableFuture<Result> submit(FabricWorldSnapshotService collected,
                                            PlayerState player, Vector3 goal,
                                            double gridResolution, SearchBudget budget) {
        if (collected == null || player == null || goal == null)
            throw new IllegalArgumentException("collected snapshot, player and goal required");
        if (!collected.isComplete())
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.INCOMPLETE,
                    null, "snapshot collection incomplete; not planning", 0, 0, 0, false, false));
        if (!player.groundNavigationEligible())
            return CompletableFuture.completedFuture(new Result(0, NavigationCoordinator.Status.REJECTED,
                    null, "player state not eligible for ground navigation", 0, 0, 0, false, false));
        lastSnapshotRevision = collected.contentRevision();
        return coordinator.submit(collected.collectorForSubmit(), player, goal, gridResolution, budget)
                .thenApply(r -> new Result(r.requestId(), r.status(), r.path(), r.note(),
                        r.snapshotRevision(), r.expandedNodes(), r.elapsedNanos(),
                        r.geometryValid(), r.coverageComplete()));
    }

    /** Client thread: final consistency gate before a result may be shown/used. */
    public Result acceptResult(Result res, ClientWorld currentWorld, PlayerState currentPlayer,
                               long currentSnapshotRevision, String currentDimension) {
        if (res == null) return null;
        var r = coordinator.acceptResult(new NavigationCoordinator.Result(res.requestId(), res.status(),
                        res.path(), res.note(), res.snapshotRevision(), res.expandedNodes(),
                        res.elapsedNanos(), res.geometryValid(), res.coverageComplete()),
                currentWorld, currentPlayer, currentSnapshotRevision, currentDimension);
        return new Result(r.requestId(), r.status(), r.path(), r.note(), r.snapshotRevision(),
                r.expandedNodes(), r.elapsedNanos(), r.geometryValid(), r.coverageComplete());
    }

    public void cancelActive() { coordinator.cancelActive(); }
    public Result lastResult() {
        var r = coordinator.lastResult();
        return r == null ? null : new Result(r.requestId(), r.status(), r.path(), r.note(),
                r.snapshotRevision(), r.expandedNodes(), r.elapsedNanos(), r.geometryValid(), r.coverageComplete());
    }
    public long lastSnapshotRevision() { return lastSnapshotRevision; }
    public ClientWorld boundWorld() { return boundWorld; }
    public String dimension() { return dimension; }
    public void shutdown() { coordinator.cancelActive(); executor.shutdownNow(); }
}
