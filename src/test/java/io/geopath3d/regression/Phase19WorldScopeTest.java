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
