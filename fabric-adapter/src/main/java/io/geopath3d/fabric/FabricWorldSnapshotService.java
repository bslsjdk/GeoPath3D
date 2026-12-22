package io.geopath3d.fabric;

import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.WorldStateSource;
import net.minecraft.block.ShapeContext;
import net.minecraft.client.network.ClientPlayerEntity;

/**
 * PHASE-18: Fabric binding of the Minecraft-free {@link IncrementalSnapshotCollector}.
 *
 * Client thread only: every ClientWorld read happens in {@link #collectSlice(int)}. The heavy
 * work (planning, collision checks, support index) runs on a worker over the immutable snapshot.
 * The player ShapeContext is set once per collection and used for all block collision shapes
 * (never CollisionContext.empty()).
 */
public final class FabricWorldSnapshotService {
    private final FabricWorldStateSource source;
    private final IncrementalSnapshotCollector collector;

    public FabricWorldSnapshotService(FabricWorldStateSource source, int minX, int minY, int minZ,
                                      int maxX, int maxY, int maxZ, double gridResolution,
                                      int blocksPerSlice) {
        if (source == null) throw new IllegalArgumentException("source required");
        this.source = source;
        this.collector = new IncrementalSnapshotCollector(source, source.world(),
                String.valueOf(source.world().getRegistryKey()),
                minX, minY, minZ, maxX, maxY, maxZ, blocksPerSlice);
    }

    /** Client thread: installs the real player ShapeContext used by collision shape reads. */
    public void setPlayerContext(ClientPlayerEntity player) {
        source.setPlayerContext(ShapeContext.of(player));
    }

    public void cancel() { collector.cancel(); }
    public boolean isCancelled() { return collector.isCancelled(); }
    public boolean isComplete() { return collector.isComplete(); }
    public long scannedBlocks() { return collector.scannedBlocks(); }
    public long sliceCount() { return collector.sliceCount(); }
    public int restartCount() { return collector.restartCount(); }
    public long totalNanos() { return collector.totalNanos(); }
    public int minX() { return collector.minX(); } public int minY() { return collector.minY(); } public int minZ() { return collector.minZ(); }
    public int maxX() { return collector.maxX(); } public int maxY() { return collector.maxY(); } public int maxZ() { return collector.maxZ(); }

    public boolean collectSlice(int maxBlocksThisSlice) { return collector.collectSlice(maxBlocksThisSlice); }

    public boolean stillCurrent(Object currentWorld, String currentDimension) {
        return collector.worldToken() == currentWorld && collector.dimension().equals(currentDimension);
    }

    /** Builds the immutable snapshot; only valid when complete. */
    public MinecraftWorldSnapshotProvider.Result buildResult() {
        return collector.build().result();
    }

    public long contentRevision() { return collector.contentRevision(); }
    public io.geopath3d.runtime.RegionVersion completedVersion() { return collector.completedVersion(); }
    /** PHASE-20: the version of the current scan pass (baseline after the last restart). */
    public io.geopath3d.runtime.RegionVersion baselineVersion() { return collector.currentBaselineVersion(); }
    public String inconsistency() { return collector.inconsistency(); }
    public boolean isConsistent() { return collector.isConsistent(); }
    public io.geopath3d.runtime.ChunkCoverage coverage() {
        return collector.build().coverage();
    }

    public io.geopath3d.runtime.RegionVersion currentRegionVersion() {
        return io.geopath3d.runtime.RegionVersion.capture(source, source.world(),
                String.valueOf(source.world().getRegistryKey()),
                collector.minX(), collector.minZ(), collector.maxX(), collector.maxZ());
    }

    /** Package-private bridge for the coordinator (same adapter). */
    io.geopath3d.runtime.IncrementalSnapshotCollector collectorForSubmit() { return collector; }
}
