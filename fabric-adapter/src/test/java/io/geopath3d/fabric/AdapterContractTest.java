package io.geopath3d.fabric;

import io.geopath3d.runtime.WorldStateSource;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-18: contract tests for the Fabric adapter's Minecraft-free runtime layer. These run in
 * CI without a Minecraft client (the live ClientWorld path is covered by ClientSelfTest on a
 * real client). They verify the coordinator/stale/cancel/coverage contracts the adapter relies on.
 */
class AdapterContractTest {
    @Test void adapterRuntimeContractsAreWired() throws Exception {
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-1", "overworld");
            assertEquals("world-1", coord.boundWorldToken());
            assertEquals("overworld", coord.boundDimension());
            // incomplete collector must not be planned
            WorldStateSource empty = new WorldStateSource() {
                @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
                @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return null; }
                @Override public long environmentVersion() { return 1; }
                @Override public long chunkVersion(int x, int z) { return 0; }
                @Override public int minY() { return -64; }
                @Override public int maxY() { return 319; }
            };
            IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(empty, "world-1", "overworld",
                    0, 0, 0, 15, 2, 15, 100);
            assertFalse(c.collectSlice(10), "not complete yet"); // 16*3*16=768 blocks, 10 per slice
            PlayerState p = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8,
                    true, false, false, false, false, false);
            var res = coord.submit(c, p, new Vector3(5.5, 1.0, 0.5), 0.5,
                    SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                    .get(10, TimeUnit.SECONDS);
            assertEquals(NavigationCoordinator.Status.INCOMPLETE, res.status(),
                    "incomplete snapshot must never be planned");
        } finally {
            ex.shutdownNow();
        }
    }

    @Test void worldIdentityIsPartOfStaleGate() {
        NavigationCoordinator coord = new NavigationCoordinator(Runnable::run);
        coord.bindWorld("world-A", "overworld");
        var stale = coord.acceptResult(new NavigationCoordinator.Result(1,
                        NavigationCoordinator.Status.USABLE, null, "x", 1, 0, 0, true, true),
                "world-B", null, 1, "overworld");
        assertEquals(NavigationCoordinator.Status.STALE, stale.status());
    }
}
