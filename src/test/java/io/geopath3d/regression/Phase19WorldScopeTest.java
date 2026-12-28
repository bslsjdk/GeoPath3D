package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.*;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-19 section 7: execution-time world safety is spatial. A change outside the path's
 * chunks must not invalidate the path; a change inside the path's chunks must.
 */
class Phase19WorldScopeTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        W() { for (int cx = 0; cx <= 2; cx++) for (int cz = 0; cz <= 2; cz++) states.put(ck(cx, cz), ChunkState.LOADED); }
        void bump(int cx, int cz) { versions.computeIfAbsent(ck(cx, cz), k -> new AtomicLong()).incrementAndGet(); }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    @Test void subsetGateIgnoresChangesOutsidePathChunks() {
        W w = new W();
        RegionVersion snapshot = RegionVersion.capture(w, "world", "overworld", 0, 0, 47, 47);
        var keys = RegionVersion.pathChunkKeys(List.of(new Vector3(0.5, 1, 0.5), new Vector3(20.5, 1, 0.5)), 1.0);
        w.bump(2, 2); // unrelated chunk in the collected region changed during planning
        RegionVersion live = RegionVersion.capture(w, "world", "overworld", 0, 0, 47, 47);
        assertFalse(snapshot.matches(live), "whole region changed");
        assertTrue(snapshot.subset(keys).matches(live.subset(keys)), "path chunks unchanged -> still usable");
        w.bump(1, 0); // chunk the path crosses changes
        RegionVersion live2 = RegionVersion.capture(w, "world", "overworld", 0, 0, 47, 47);
        assertFalse(snapshot.subset(keys).matches(live2.subset(keys)), "path chunk changed -> stale");
    }

    // PHASE-19 section 7: corridor-scoped decision inside a chunk the path crosses.
    @Test void blockChangeInCorridorIsStaleButFarChangeInSameChunkIsNot() {
        W w = new W();
        var keys = List.of(new ChunkKey(0, 0), new ChunkKey(1, 0));
        RegionVersion before = RegionVersion.captureForChunks(w, "world", "overworld", keys);
        var path = List.of(new Vector3(0.5, 1, 0.5), new Vector3(20.5, 1, 0.5));
        w.bump(0, 0);
        RegionVersion after = RegionVersion.captureForChunks(w, "world", "overworld", keys);
        assertFalse(before.matches(after));

        // a change 8 blocks away from the path in the same chunk: not in the corridor
        var far = List.of(new WorldStateSource.BlockChange(5, 1, 8, 1));
        var d1 = PathVersionGate.evaluate(before, after, far, true, path, 0.9, 2.5);
        assertFalse(d1.stale(), "far change should not stale: " + d1.reason());

        // a change directly on the path corridor
        var near = List.of(new WorldStateSource.BlockChange(5, 1, 0, 1));
        var d2 = PathVersionGate.evaluate(before, after, near, true, path, 0.9, 2.5);
        assertTrue(d2.stale(), "corridor change must stale");
        assertTrue(d2.reason().contains("corridor"), d2.reason());

        // change at the path height but far above/below does not matter
        var high = List.of(new WorldStateSource.BlockChange(5, 20, 0, 1));
        var d3 = PathVersionGate.evaluate(before, after, high, true, path, 0.9, 2.5);
        assertFalse(d3.stale(), "vertical-out-of-range change should not stale: " + d3.reason());

        // no complete change records -> conservative stale
        var d4 = PathVersionGate.evaluate(before, after, null, false, path, 0.9, 2.5);
        assertTrue(d4.stale(), "no change records must be conservative");

        // chunk state change always stale
        w.states.put(W.ck(1, 0), WorldStateSource.ChunkState.UNLOADED);
        RegionVersion after2 = RegionVersion.captureForChunks(w, "world", "overworld", keys);
        var d5 = PathVersionGate.evaluate(before, after2, List.of(), true, path, 0.9, 2.5);
        assertTrue(d5.stale(), "chunk state change must stale");
    }

    @Test void changeOutsidePathChunksDoesNotInvalidate() {
        W w = new W();
        RegionVersion path = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        RegionVersion before = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        w.bump(2, 2); // change in a chunk the path does not touch
        RegionVersion after = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        assertTrue(path.matches(before));
        assertTrue(path.matches(after), "unrelated chunk change must not invalidate the path");
    }

    @Test void changeInsidePathChunksInvalidates() {
        W w = new W();
        RegionVersion path = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        w.bump(1, 0); // change in a chunk the path crosses
        RegionVersion after = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        assertFalse(path.matches(after), "change on the path's chunks must invalidate the path");
    }

    @Test void changedPathChunkUnexplainedByRecordsIsConservativeStale() {
        W w = new W();
        var keys = List.of(new ChunkKey(0, 0), new ChunkKey(1, 0));
        RegionVersion before = RegionVersion.captureForChunks(w, "world", "overworld", keys);
        var path = List.of(new Vector3(0.5, 1, 0.5), new Vector3(20.5, 1, 0.5));
        w.bump(1, 0); // path chunk version changes
        RegionVersion after = RegionVersion.captureForChunks(w, "world", "overworld", keys);
        // complete records only contain an unrelated change in chunk (2,2): nothing explains
        // the version change of path chunk (1,0), so the gate must stay conservative.
        var unrelated = List.of(new WorldStateSource.BlockChange(42, 1, 42,
                42, 1, 42, 42, 1, 42, 2, "block_update"));
        var d = PathVersionGate.evaluate(before, after, unrelated, true, path, 0.9, 2.5);
        assertTrue(d.stale(), "unexplained changed path chunk must stale: " + d.reason());
        assertTrue(d.reason().toLowerCase().contains("explain")
                        || d.reason().toLowerCase().contains("record"),
                "reason should mention missing explaining record: " + d.reason());
    }

    @Test void unloadInsidePathChunksInvalidatesEvenWithSameVersion() {
        W w = new W();
        RegionVersion path = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        w.states.put(W.ck(1, 0), WorldStateSource.ChunkState.UNLOADED);
        RegionVersion after = RegionVersion.captureForChunks(w, "world", "overworld",
                List.of(new ChunkKey(0, 0), new ChunkKey(1, 0)));
        assertFalse(path.matches(after), "chunk state change must invalidate even if version did not bump");
    }
}
