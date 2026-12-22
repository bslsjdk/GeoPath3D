package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.*;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import org.junit.jupiter.api.Test;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-18 safety acceptance (Minecraft-free runtime layer): world data transitions, player
 * CollisionContext-driven shape changes, dimension/world switch, snapshot collection during edits.
 */
class Phase18WorldSafetyTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        long env = 1;
        static long k(int x, int y, int z) {
            return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
        }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void load(int x0, int z0, int x1, int z1) {
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) states.put(ck(cx, cz), ChunkState.LOADED);
        }
        void set(int x, int y, int z, Shape3D s) {
            if (s == null) blocks.remove(k(x, y, z)); else blocks.put(k(x, y, z), s);
            env++;
            versions.computeIfAbsent(ck(x >> 4, z >> 4), c -> new AtomicLong()).incrementAndGet();
        }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static IncrementalSnapshotCollector collect(W w, Object token, String dim, int x0, int y0, int z0, int x1, int y1, int z1) {
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, token, dim, x0, y0, z0, x1, y1, z1, 100000);
        while (!c.collectSlice(100000)) { }
        return c;
    }

    @Test void loadedUnloadedAndUpdatingStatesAreDistinct() {
        W w = new W();
        w.load(0, 0, 47, 15);
        w.states.put(W.ck(1, 0), WorldStateSource.ChunkState.UPDATING);
        IncrementalSnapshotCollector c = collect(w, "w", "overworld", 0, 0, 0, 47, 2, 15);
        var cov = c.build().coverage();
        assertEquals(ChunkCoverage.State.LOADED, cov.stateAt(1, 1));
        assertEquals(ChunkCoverage.State.UPDATING, cov.stateAt(20, 1));
        assertEquals(ChunkCoverage.State.OUTSIDE_REQUEST, cov.stateAt(100, 1));
        assertFalse(cov.fullyLoaded());
        assertFalse(cov.covers(AABB.of(20, 1, 1, 21, 2, 2)));
    }

    @Test void blockPlaceAndBreakReflectedInNextSnapshot() {
        W w = new W();
        w.load(0, 0, 15, 15);
        var c1 = collect(w, "w", "overworld", 0, 0, 0, 15, 2, 15);
        assertEquals(0, c1.build().snapshot().objectCount());
        w.set(5, 1, 5, new BoxShape(AABB.of(5, 1, 5, 6, 2, 6)));
        var c2 = collect(w, "w", "overworld", 0, 0, 0, 15, 2, 15);
        assertEquals(1, c2.build().snapshot().objectCount(), "placed block appears");
        assertNotEquals(c1.build().revision(), c2.build().revision());
        w.set(5, 1, 5, null);
        var c3 = collect(w, "w", "overworld", 0, 0, 0, 15, 2, 15);
        assertEquals(0, c3.build().snapshot().objectCount(), "broken block disappears");
    }

    @Test void multiBlockUpdateChangesShapeAndRevision() {
        W w = new W();
        w.load(0, 0, 15, 15);
        // stair-like compound (2 boxes) then a corner (3 boxes)
        w.set(5, 1, 5, new io.geopath3d.geometry.CompoundShape(java.util.List.of(
                new BoxShape(AABB.of(5, 1, 5, 6, 1.5, 6)),
                new BoxShape(AABB.of(5, 1.5, 5, 6, 2, 5.5)))));
        var c1 = collect(w, "w", "overworld", 0, 0, 0, 15, 2, 15);
        long r1 = c1.build().revision();
        w.set(5, 1, 5, new io.geopath3d.geometry.CompoundShape(java.util.List.of(
                new BoxShape(AABB.of(5, 1, 5, 6, 1.5, 6)),
                new BoxShape(AABB.of(5, 1.5, 5, 6, 2, 5.5)),
                new BoxShape(AABB.of(5.5, 1.5, 5.5, 6, 2, 6)))));
        var c2 = collect(w, "w", "overworld", 0, 0, 0, 15, 2, 15);
        assertNotEquals(r1, c2.build().revision(), "neighbor shape change must change revision");
    }

    @Test void chunkUnloadDuringCollectionLeavesUnknownNotAir() {
        W w = new W();
        w.load(0, 0, 31, 15);
        for (int x = 0; x <= 31; x++)
            for (int z = 0; z <= 15; z++)
                w.set(x, 0, z, new BoxShape(AABB.of(x, 0, z, x + 1, 1, z + 1)));
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 31, 1, 15, 50);
        // collect a little, then unload the right chunk before it is reached
        c.collectSlice(50);
        w.states.put(W.ck(1, 0), WorldStateSource.ChunkState.UNLOADED);
        while (!c.collectSlice(50000)) { }
        var cov = c.build().coverage();
        assertFalse(cov.covers(AABB.of(20, 1, 5, 21, 2, 6)), "unloaded chunk must not be covered");
    }

    @Test void dimensionSwitchMakesOldWorldRevisionDifferent() {
        W w = new W();
        w.load(0, 0, 15, 15);
        w.set(5, 0, 5, new BoxShape(AABB.of(5, 0, 5, 6, 1, 6)));
        var overworld = collect(w, "world-A", "overworld", 0, 0, 0, 15, 2, 15);
        var nether = collect(w, "world-A", "the_nether", 0, 0, 0, 15, 2, 15);
        assertNotEquals(overworld.build().revision(), nether.build().revision(),
                "dimension is part of the content revision");
    }

    @Test void editDuringCollectionIsDetectedByRevisionChange() {
        W w = new W();
        w.load(0, 0, 15, 15);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "w", "overworld",
                0, 0, 0, 15, 2, 15, 20);
        c.collectSlice(20);
        w.set(1, 1, 1, new BoxShape(AABB.of(1, 1, 1, 2, 2, 2)));
        long revBefore = c.contentRevision();
        while (!c.collectSlice(20000)) { }
        long revAfter = c.contentRevision();
        assertNotEquals(revBefore, revAfter, "edit during collection changes the revision");
    }

    @Test void playerCollisionShapeMatchesRealBox() {
        PlayerState p = PlayerState.ofMinecraftFeet(10.0, 64.0, -5.0, 0.6, 1.8,
                true, false, false, false, false, false);
        AABB box = p.box();
        assertEquals(9.7, box.minX(), 1e-12);
        assertEquals(10.3, box.maxX(), 1e-12);
        assertEquals(64.0, box.minY(), 1e-12);
        assertEquals(65.8, box.maxY(), 1e-12);
        assertEquals(-5.3, box.minZ(), 1e-12);
        assertEquals(-4.7, box.maxZ(), 1e-12);
        MovementProfile profile = MinecraftPlayerProfiles.fromState(p);
        assertEquals(1.8, profile.collisionShape().worldBounds(io.geopath3d.math.Transform3D.translation(p.feet())).sizeY(), 1e-12);
    }
}
