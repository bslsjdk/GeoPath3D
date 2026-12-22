package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.runtime.LocalSupportQuery;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-20 section 4: ground support uses real collision sub-shapes (fence, stair, slab, panes),
 * never a block's enclosing bounding box. Unknown chunks are never ground.
 */
class Phase20SupportTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        W() { for (int cx = -2; cx <= 2; cx++) for (int cz = -2; cz <= 2; cz++) states.put(ck(cx, cz), ChunkState.LOADED); }
        void put(int x, int y, int z, Shape3D s) { blocks.put(k(x, y, z), s); }
        void put(int x, int y, int z, AABB b) { put(x, y, z, new BoxShape(b)); }
        void unload(int cx, int cz) { states.put(ck(cx, cz), ChunkState.UNLOADED); }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 0; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static PlayerState at(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    @Test void fullBlockSupportsPlayer() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 1, 1));
        assertTrue(LocalSupportQuery.isSupported(w, at(0.5, 1.0, 0.5)));
    }

    @Test void airBelowPlayerIsNotSupport() {
        W w = new W();
        assertFalse(LocalSupportQuery.isSupported(w, at(0.5, 1.0, 0.5)));
    }

    @Test void slabSupportsOnlyAtItsTop() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 0.5, 1));
        assertTrue(LocalSupportQuery.isSupported(w, at(0.5, 0.5, 0.5)), "standing on the slab top");
        assertFalse(LocalSupportQuery.isSupported(w, at(0.5, 1.0, 0.5)), "1 block above the slab top is air");
    }

    @Test void stairsHaveSupportOnTheTopStepOnly() {
        W w = new W();
        // stair: lower half 0..0.5 + upper step x 0..0.5, y 0.5..1
        w.put(0, 0, 0, new CompoundShape(List.of(
                new BoxShape(AABB.of(0, 0, 0, 1, 0.5, 1)),
                new BoxShape(AABB.of(0, 0.5, 0, 0.5, 1.0, 1)))));
        assertTrue(LocalSupportQuery.isSupported(w, at(0.25, 1.0, 0.5)), "on the upper step");
        assertTrue(LocalSupportQuery.isSupported(w, at(0.75, 0.5, 0.5)), "on the lower half");
        assertFalse(LocalSupportQuery.isSupported(w, at(0.95, 1.0, 0.5)), "air above the lower half");
    }

    @Test void fenceEnclosingBoxDoesNotGiveFalseSupportOverTheGap() {
        W w = new W();
        // fence: central post + a thin arm, no floor over x 0.8..1.0
        w.put(0, 0, 0, new CompoundShape(List.of(
                new BoxShape(AABB.of(0.4, 0, 0.4, 0.6, 1.5, 0.6)),
                new BoxShape(AABB.of(0.0, 0.4, 0.4, 1.0, 0.6, 0.6)))));
        // player footprint x 0.7..1.3, z 0.2..0.8: only the thin arm (y 0.6) is below, feet at y=1.5
        assertFalse(LocalSupportQuery.isSupported(w, at(1.0, 1.5, 0.5)),
                "enclosing box would cover the footprint; real sub-boxes do not");
    }

    @Test void fencePostSupportsPlayerDirectlyAboveIt() {
        W w = new W();
        w.put(0, 0, 0, new CompoundShape(List.of(
                new BoxShape(AABB.of(0.4, 0, 0.4, 0.6, 1.5, 0.6)),
                new BoxShape(AABB.of(0.0, 0.4, 0.4, 1.0, 0.6, 0.6)))));
        assertTrue(LocalSupportQuery.isSupported(w, at(0.5, 1.5, 0.5)), "post top under the footprint");
    }

    @Test void supportOnlyFromTheEdgeWithPartialFootprint() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 1, 1));
        assertTrue(LocalSupportQuery.isSupported(w, at(0.95, 1.0, 0.5)), "footprint overlaps the block edge");
        assertFalse(LocalSupportQuery.isSupported(w, at(1.35, 1.0, 0.5)), "footprint fully outside the block");
    }

    @Test void adjacentCollisionWithoutSupportUnderFeetIsNotGround() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 1, 1));
        w.put(1, 1, 0, AABB.of(1, 1, 0, 2, 2, 1)); // wall beside, at feet height, not below
        assertTrue(LocalSupportQuery.isSupported(w, at(0.5, 1.0, 0.5)));
        assertFalse(LocalSupportQuery.isSupported(w, at(1.5, 1.0, 0.5)), "beside the wall, nothing under feet");
    }

    @Test void unknownChunkBelowIsNeverSupport() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 1, 1));
        w.unload(0, 0);
        assertFalse(LocalSupportQuery.isSupported(w, at(0.5, 1.0, 0.5)), "unloaded chunk is not ground");
    }

    @Test void playerOffGroundIsNotEligible() {
        W w = new W();
        w.put(0, 0, 0, AABB.of(0, 0, 0, 1, 1, 1));
        PlayerState air = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8,
                false, false, false, false, false, false);
        assertFalse(LocalSupportQuery.isSupported(w, air));
    }
}
