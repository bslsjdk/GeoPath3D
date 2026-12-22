package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.*;
import org.junit.jupiter.api.Test;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-19: live-world version consistency failure tests. These reproduce real state transitions
 * (block edits, chunk unload/reload, world switches) against the collector and coordinator.
 */
class Phase19ConsistencyTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        long env = 1;
        boolean reliable = true;
        long shapeCalls;
        static long k(int x, int y, int z) {
            return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
        }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void load(int x0, int z0, int x1, int z1) {
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) states.put(ck(cx, cz), ChunkState.LOADED);
        }
        void unload(int x, int z) { states.put(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        void reload(int x, int z) { states.put(ck(x >> 4, z >> 4), ChunkState.LOADED); }
        void set(int x, int y, int z, Shape3D s) {
            if (s == null) blocks.remove(k(x, y, z)); else blocks.put(k(x, y, z), s);
            env++;
            versions.computeIfAbsent(ck(x >> 4, z >> 4), c -> new AtomicLong()).incrementAndGet();
        }
        void floor(int x0, int z0, int x1, int z1, double topY) {
            for (int x = x0; x <= x1; x++)
                for (int z = z0; z <= z1; z++)
                    set(x, (int) Math.floor(topY) - 1, z, new BoxShape(AABB.of(x, topY - 1, z, x + 1, topY, z + 1)));
        }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { shapeCalls++; return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static PlayerState player(double x, double z) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static IncrementalSnapshotCollector collector(W w, int perSlice) {
        return new IncrementalSnapshotCollector(w, "world-A", "overworld", 0, 0, 0, 15, 2, 15, perSlice);
    }

    private static RegionVersion version(W w) {
        return RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15);
    }

    private static RegionVersion version(W w, Object worldToken, String dim) {
        return RegionVersion.capture(w, worldToken, dim, 0, 0, 15, 15);
    }

    private static SearchBudget budget() {
        return SearchBudget.of(20_000_000_000L, 2_000_000, 20_000_000, 2_000_000, 2_000_000);
    }

    // 1. block changes inside the same chunk while collecting
    @Test void blockChangeInSameChunkDuringCollectionRestartsOrInvalidates() {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 40);
        c.collectSlice(40);
        // edit a block in the chunk being collected
        w.set(8, 0, 8, new BoxShape(AABB.of(8, 0, 8, 9, 2, 9)));
        boolean done = false;
        int guard = 0;
        while (!done && guard++ < 200) done = c.collectSlice(40);
        assertTrue(done);
        // either the collection restarted (revision reflects new data) or it is marked inconsistent
        var snap = c.build();
        assertTrue(snap.snapshot().objectCount() >= 256, "snapshot built");
        boolean hasEdit = snap.snapshot().objects().stream()
                .anyMatch(o -> o.shape().localBounds().maxY() > 1.5 && o.shape().localBounds().minX() >= 8);
        assertTrue(hasEdit, "edit made during collection must be reflected or collection invalidated");
    }

    // 2. chunk unload during collection
    @Test void chunkUnloadDuringCollectionMarksUnknown() {
        W w = new W();
        w.load(0, 0, 31, 15);
        w.floor(0, 0, 31, 15, 1.0);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "world-A", "overworld", 0, 0, 0, 31, 2, 15, 50);
        c.collectSlice(50);
        w.unload(16, 0);
        int guard = 0;
        while (!c.collectSlice(5000) && guard++ < 200) { }
        var cov = c.build().coverage();
        assertFalse(cov.covers(AABB.of(20, 1, 5, 21, 2, 6)), "unloaded chunk must not be covered");
    }

    // 3. chunk unload then reload during collection (content same, but state changed)
    @Test void chunkUnloadAndReloadDuringCollectionIsDetected() {
        W w = new W();
        w.load(0, 0, 31, 15);
        w.floor(0, 0, 31, 15, 1.0);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "world-A", "overworld", 0, 0, 0, 31, 2, 15, 50);
        c.collectSlice(50);
        w.unload(16, 0);
        c.collectSlice(50);
        w.reload(16, 0);
        int guard = 0;
        while (!c.collectSlice(5000) && guard++ < 300) { }
        var cov = c.build().coverage();
        assertTrue(cov.covers(AABB.of(20, 1, 5, 21, 2, 6)), "reloaded chunk covered again after restart");
    }

    // 4. block change after collection completed, before planning starts
    @Test void blockChangeAfterCollectionBeforePlanningMakesResultStale() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        long revAtCollect = c.contentRevision();
        // edit after collection
        w.set(5, 0, 5, new BoxShape(AABB.of(5, 0, 5, 6, 2, 6)));
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var res = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget())
                    .get(20, java.util.concurrent.TimeUnit.SECONDS);
            // current world revision is now different from snapshot revision
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status(),
                    "world changed after collection must make result stale");
        } finally { ex.shutdownNow(); }
    }

    // 5. block change during planning
    @Test void blockChangeDuringPlanningIsDetected() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var fut = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget());
            w.set(3, 0, 3, new BoxShape(AABB.of(3, 0, 3, 4, 2, 4)));
            var res = fut.get(20, java.util.concurrent.TimeUnit.SECONDS);
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status());
        } finally { ex.shutdownNow(); }
    }

    // 6. chunk version changes during planning without content change (version token must catch it)
    @Test void chunkVersionChangeDuringPlanningIsDetected() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var fut = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget());
            // bump chunk version only
            w.versions.computeIfAbsent(W.ck(0, 0), k -> new AtomicLong()).incrementAndGet();
            var res = fut.get(20, java.util.concurrent.TimeUnit.SECONDS);
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status(),
                    "chunk version change during planning must stale the result");
        } finally { ex.shutdownNow(); }
    }

    // 7. world switch during planning
    @Test void worldSwitchDuringPlanningIsDetected() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var fut = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget());
            coord.bindWorld("world-B", "overworld");
            var res = fut.get(20, java.util.concurrent.TimeUnit.SECONDS);
            var accepted = coord.acceptResult(res, "world-B", player(0.5, 0.5), version(w, "world-B", "overworld"), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status());
        } finally { ex.shutdownNow(); }
    }

    // 8. block change after planning completed, before accepting result
    @Test void blockChangeAfterPlanningBeforeAcceptIsDetected() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var res = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget())
                    .get(20, java.util.concurrent.TimeUnit.SECONDS);
            w.set(7, 0, 7, new BoxShape(AABB.of(7, 0, 7, 8, 2, 8)));
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status());
        } finally { ex.shutdownNow(); }
    }

    // 9. older request returns after newer request
    @Test void olderRequestReturningLateIsStale() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var first = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget());
            var second = coord.submit(c, player(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), 0.5, budget());
            var r1 = first.get(20, java.util.concurrent.TimeUnit.SECONDS);
            var r2 = second.get(20, java.util.concurrent.TimeUnit.SECONDS);
            var acceptedOld = coord.acceptResult(r1, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertEquals(NavigationCoordinator.Status.STALE, acceptedOld.status());
            var acceptedNew = coord.acceptResult(r2, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertTrue(acceptedNew.usable());
        } finally { ex.shutdownNow(); }
    }

    // 10. neighbor-dependent change: the hook bumps the 3x3 chunk neighborhood; the collector
    // must notice the version change in the region and restart instead of keeping mixed data.
    @Test void neighborDependentVersionBumpRestartsCollection() {
        W w = new W();
        w.load(0, 0, 31, 15);
        w.floor(0, 0, 31, 15, 1.0);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "world-A", "overworld", 0, 0, 0, 31, 2, 15, 50);
        c.collectSlice(50);
        // simulate the Fabric hook: a fence placed at chunk boundary bumps both chunks' versions
        w.set(16, 0, 8, new BoxShape(AABB.of(16, 0, 8, 17, 2, 9)));
        w.versions.computeIfAbsent(W.ck(0, 0), k -> new AtomicLong()).incrementAndGet();
        int guard = 0;
        while (!c.collectSlice(5000) && guard++ < 300) { }
        assertTrue(c.isComplete());
        assertTrue(c.isConsistent());
        var snap = c.build();
        assertTrue(snap.snapshot().objects().stream()
                .anyMatch(o -> o.shape().localBounds().minX() == 16 && o.shape().localBounds().maxY() == 2.0),
                "neighbor-dependent edit must be present in the consistent snapshot");
    }

    // 11. unreliable versions must conservatively reject results that cannot be proven current
    @Test void unreliableVersionSourceRejectsResultItCannotProve() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        // versions become unreliable AFTER collection: the gate cannot prove the result is current
        w.reliable = false;
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var res = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget())
                    .get(20, java.util.concurrent.TimeUnit.SECONDS);
            var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
            assertFalse(accepted.usable(), "unreliable versions must not be accepted as current");
            assertEquals(NavigationCoordinator.Status.STALE, accepted.status());
            // an unreliable source also cannot complete a new collection at all
            IncrementalSnapshotCollector c2 = collector(w, 100000);
            assertFalse(c2.collectSlice(100000));
            assertNotNull(c2.inconsistency());
            assertFalse(c2.isConsistent());
        } finally { ex.shutdownNow(); }
    }

    // 12. rapid repeated changes never make an old result usable again
    @Test void rapidChangesKeepOldResultStale() throws Exception {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.floor(0, 0, 15, 15, 1.0);
        IncrementalSnapshotCollector c = collector(w, 100000);
        while (!c.collectSlice(100000)) { }
        ExecutorService ex = Executors.newSingleThreadExecutor();
        try {
            NavigationCoordinator coord = new NavigationCoordinator(ex);
            coord.bindWorld("world-A", "overworld");
            var res = coord.submit(c, player(0.5, 0.5), new Vector3(10.5, 1.0, 0.5), 0.5, budget())
                    .get(20, java.util.concurrent.TimeUnit.SECONDS);
            long rev = c.contentRevision();
            for (int i = 0; i < 20; i++) {
                w.set(3, 0, 3, new BoxShape(AABB.of(3, 0, 3, 4, 2 + (i % 2), 4)));
                var accepted = coord.acceptResult(res, "world-A", player(0.5, 0.5), version(w), "overworld");
                assertEquals(NavigationCoordinator.Status.STALE, accepted.status(), "change " + i);
            }
        } finally { ex.shutdownNow(); }
    }
}
