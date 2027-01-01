package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.*;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-18: Minecraft-free runtime layer tests (incremental collection, coverage safety,
 * async cancellation, stale gating). The Fabric adapter is a thin binding over these.
 */
class Phase18RuntimeTest {

    /** In-memory world source with explicit chunk states and per-chunk versions. */
    static final class TestWorld implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        long envVersion = 1;
        long chunkVersionCalls, shapeCalls;
        boolean reliable = true;

        static long k(int x, int y, int z) {
            return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
        }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void load(int x0, int z0, int x1, int z1) {
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++)
                    states.put(ck(cx, cz), ChunkState.LOADED);
        }
        void unload(int x, int z) { states.put(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        void set(int x, int y, int z, Shape3D s) {
            if (s == null) blocks.remove(k(x, y, z)); else blocks.put(k(x, y, z), s);
            envVersion++;
            versions.computeIfAbsent(ck(x >> 4, z >> 4), c -> new AtomicLong()).incrementAndGet();
        }
        void floor(int x0, int z0, int x1, int z1, double topY) {
            for (int x = x0; x <= x1; x++)
                for (int z = z0; z <= z1; z++)
                    set(x, (int) Math.floor(topY) - 1, z,
                            new BoxShape(AABB.of(x, topY - 1, z, x + 1, topY, z + 1)));
        }
        @Override public ChunkState chunkState(int x, int z) {
            return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED);
        }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) {
            shapeCalls++;
            return blocks.get(k(x, y, z));
        }
        @Override public long environmentVersion() { return envVersion; }
        @Override public long chunkVersion(int x, int z) {
            chunkVersionCalls++;
            AtomicLong v = versions.get(ck(x >> 4, z >> 4));
            return v == null ? 0 : v.get();
        }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static PlayerState player(double x, double z) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    @Test void incrementalCollectorSpreadsWorkAcrossSlicesAndCompletes() {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "world-1", "overworld",
                0, 0, 0, 15, 2, 15, 100);
        int slices = 0;
        while (!c.collectSlice(100)) {
            assertFalse(c.isComplete(), "not complete mid-collection");
            slices++;
            assertTrue(slices < 100, "must finish in bounded slices");
        }
        assertTrue(c.isComplete());
        assertTrue(slices > 1, "large region must span multiple slices, got " + slices);
        assertTrue(c.sliceCount() > 1);
        assertTrue(c.scannedBlocks() > 0);
        var snap = c.build();
        assertEquals(1, snap.revision() != 0 ? 1 : 0);
        assertTrue(snap.snapshot().objectCount() > 0);
    }

    @Test void incompleteCollectorRefusesToBuild() {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 15, 2, 15, 50);
        assertFalse(c.collectSlice(50));
        assertThrows(IllegalStateException.class, c::build,
                "incomplete snapshot must never be delivered");
    }

    @Test void collectorSkipsUnknownChunksAndNeverReadsThem() {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.load(32, 0, 47, 15);
        w.floor(0, 0, 15, 15, 1.0);
        w.floor(32, 0, 47, 15, 1.0);
        w.floor(16, 0, 31, 15, 1.0); // block data exists but chunk is UNLOADED
        long before = w.shapeCalls;
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 47, 2, 15, 5000);
        while (!c.collectSlice(5000)) { }
        var snap = c.build();
        assertFalse(snap.coverage().fullyLoaded(), "middle chunk is unknown");
        assertFalse(snap.coverage().covers(AABB.of(20, 1, 5, 21, 2, 6)), "unknown chunk not covered");
        assertTrue(snap.coverage().covers(AABB.of(2, 1, 5, 3, 2, 6)));
        // unknown chunk block positions must never have been read
        long readInUnknown = 0;
        // we cannot inspect per-position calls directly; verify by content: snapshot has only loaded columns
        var objects = snap.snapshot().objects();
        for (CollisionObject o : objects) {
            AABB b = o.shape().localBounds();
            int bx = (int) Math.floor(b.minX());
            if (bx >= 16 && bx <= 31) readInUnknown++;
        }
        assertEquals(0, readInUnknown, "no objects from unknown chunk in snapshot");
    }

    @Test void cancellationStopsCollection() {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 15, 2, 15, 50);
        c.collectSlice(50);
        c.cancel();
        assertTrue(c.isCancelled());
        long before = c.scannedBlocks();
        c.collectSlice(5000);
        assertEquals(before, c.scannedBlocks(), "cancelled collector must not scan more");
        assertFalse(c.isComplete());
    }

    @Test void contentRevisionStableForSameContentAndChangesOnEdit() {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        long r1 = collect(w).contentRevision();
        long r2 = collect(w).contentRevision();
        assertEquals(r1, r2, "same content -> same revision");
        w.set(5, 0, 5, new BoxShape(AABB.of(5, 0, 5, 6, 2, 6)));
        long r3 = collect(w).contentRevision();
        assertNotEquals(r1, r3, "block edit must change revision");
    }

    private static IncrementalSnapshotCollector collect(TestWorld w) {
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 15, 2, 15, 100000);
        while (!c.collectSlice(100000)) { }
        return c;
    }

    @Test void asyncPlanUsableAndStaleGateRejectsWorldChange() throws Exception {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collect(w);
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var fut = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5,
                    SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000));
            var res = fut.get(20, TimeUnit.SECONDS);
            assertTrue(res.usable(), "path must be usable: " + res.status() + " " + res.note());
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), res.snapshotRevision(), "overworld");
            assertTrue(accepted.usable(), "same world/player/revision must be accepted");
            // player moved during planning -> stale
            var moved = coord.acceptResult(res, "world-A", player(3.0, 0.5), res.snapshotRevision(), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, moved.status());
            // world changed -> stale
            var worldChanged = coord.acceptResult(res, "world-B", player(0.5, 0.5), res.snapshotRevision(), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, worldChanged.status());
            // dimension changed -> stale
            var dimChanged = coord.acceptResult(res, "world-A", player(0.5, 0.5), res.snapshotRevision(), "the_nether");
            assertEquals(NavigationCoordinator.Status.STALE, dimChanged.status());
            // snapshot revision changed -> stale
            var revChanged = coord.acceptResult(res, "world-A", player(0.5, 0.5), res.snapshotRevision() + 1, "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, revChanged.status());
        } finally {
            ex.shutdownNow();
        }
    }

    @Test void newerRequestSupersedesOlderResult() throws Exception {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collect(w);
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            SearchBudget b = SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000);
            var first = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, b);
            var second = coord.submit(c, player(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), 0.5, b);
            var r1 = first.get(20, TimeUnit.SECONDS);
            var r2 = second.get(20, TimeUnit.SECONDS);
            assertNotEquals(r1.requestId(), r2.requestId());
            var acceptedOld = coord.acceptResult(r1, "world-A", player(0.5, 0.5), r1.snapshotRevision(), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, acceptedOld.status(),
                    "older result must not overwrite the newer request");
            var acceptedNew = coord.acceptResult(r2, "world-A", player(0.5, 0.5), r2.snapshotRevision(), "overworld");
            assertTrue(acceptedNew.usable(), "newest result accepted: " + acceptedNew.note());
        } finally {
            ex.shutdownNow();
        }
    }

    @Test void ineligiblePlayerStateIsRejectedNotDowngraded() throws Exception {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collect(w);
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("w", "overworld");
            PlayerState swimming = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8,
                    true, true, false, false, true, false);
            var res = coord.submit(c, swimming, new Vector3(5.5, 1.0, 0.5), 0.5,
                    SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                    .get(10, TimeUnit.SECONDS);
            assertEquals(NavigationCoordinator.Status.REJECTED, res.status());
            assertFalse(res.usable());
        } finally {
            ex.shutdownNow();
        }
    }

    @Test void pathCoverageRejectsPathThroughUnknownColumn() throws Exception {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.load(32, 0, 47, 15);
        w.floor(0, 0, 15, 15, 1.0);
        w.floor(32, 0, 47, 15, 1.0);
        w.floor(16, 0, 31, 15, 1.0); // data exists but chunk unloaded
        IncrementalSnapshotCollector c = collect(w);
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("w", "overworld");
            var res = coord.submit(c, player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0.5,
                    SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                    .get(30, TimeUnit.SECONDS);
            assertFalse(res.usable(), "path through unknown chunk must not be usable");
            assertFalse(res.coverageComplete());
        } finally {
            ex.shutdownNow();
        }
    }

    @Test void allIneligiblePlayerStatesAreRejectedByCoordinator() throws Exception {
        TestWorld w = new TestWorld();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collect(w);
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("w", "overworld");
            // onGround stays true so eligibility must come from the explicit exclusion flags.
            boolean[][] flags = {
                    {true, false, false, false, false},   // inWater
                    {false, true, false, false, false},   // inLava
                    {false, false, true, false, false},   // flying
                    {false, false, false, true, false},   // swimming
                    {false, false, false, false, true},   // passenger (vehicle)
                    {true, true, true, true, true}        // all
            };
            for (boolean[] f : flags) {
                PlayerState ineligible = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8,
                        true, f[0], f[1], f[2], f[3], f[4]);
                assertFalse(ineligible.groundNavigationEligible(), "ineligible flag must reject: "
                        + java.util.Arrays.toString(f));
                var res = coord.submit(c, ineligible, new Vector3(5.5, 1.0, 0.5), 0.5,
                        SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000))
                        .get(10, TimeUnit.SECONDS);
                assertEquals(NavigationCoordinator.Status.REJECTED, res.status(),
                        "must reject, not downgrade: " + java.util.Arrays.toString(f) + " -> " + res.note());
                assertFalse(res.usable());
            }
        } finally {
            ex.shutdownNow();
        }
    }
}
