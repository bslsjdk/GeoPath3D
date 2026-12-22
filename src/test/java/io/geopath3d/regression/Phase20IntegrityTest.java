package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.ValidationResult;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-20 section 1-3: the observed world data must be provably complete. Chunk refreshes,
 * replacement, unload, adjacent collision shapes, truncated/gapped change history and world
 * switches must all invalidate a path that could be affected.
 */
class Phase20IntegrityTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> lifecycles = new ConcurrentHashMap<>();
        long env = 1;
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void bump(int cx, int cz) { versions.computeIfAbsent(ck(cx, cz), k -> new AtomicLong()).incrementAndGet(); env++; }
        void refresh(int cx, int cz) { lifecycles.computeIfAbsent(ck(cx, cz), k -> new AtomicLong()).incrementAndGet(); env++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public long chunkLifecycleVersion(int x, int z) { AtomicLong v = lifecycles.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }

    private static PlayerState at(double x, double z) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static Path path() {
        var p = Path.of(List.of(new Vector3(0.5, 1.0, 0.5), new Vector3(10.5, 1.0, 0.5)),
                MinecraftPlayerProfiles.fromState(at(0.5, 0.5)), 1);
        return p.withValidation(ValidationResult.ok(1));
    }

    private static NavigationExecutionController.ExecutionHandle handle(W w) {
        RegionVersion v = RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15);
        ChunkCoverage cov = new ChunkCoverage(0, 15, 0, 15, 0, 2,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED));
        return new NavigationExecutionController.ExecutionHandle(1, path(), "world", "overworld", v, cov);
    }

    private static NavigationExecutionController.Input input(W w, PlayerState p,
            List<WorldStateSource.BlockChange> changes, boolean complete) {
        return new NavigationExecutionController.Input(p, "world", "overworld",
                RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15),
                false, true, true, false, System.nanoTime(), changes, complete);
    }

    // ---- 1. chunk lifecycle / full refresh ----
    @Test void fullChunkRefreshBumpsLifecycleAndStales() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of(), true));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        w.refresh(0, 0); // same chunk reloaded in place, content possibly identical
        var out = c.tick(input(w, at(0.7, 0.5), List.of(
                new WorldStateSource.BlockChange(0, 0, 0, 0, -64, 0, 15, 319, 15, 2, "chunk-refresh")), true));
        assertEquals(NavigationExecutionController.State.STALE, c.state(), c.note());
        assertTrue(out.releaseInput());
    }

    @Test void chunkLifecycleAloneCountsAsVersionChange() {
        W w = new W();
        var before = RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15);
        w.refresh(0, 0);
        var after = RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15);
        assertFalse(before.matches(after), "lifecycle change must be visible");
    }

    // ---- 2. adjacent collision shape affected region ----
    @Test void neighborChangeOutsideCorridorStillStalesWhenAffectedRegionReachesPath() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of(), true));
        w.bump(0, 0);
        // Trigger block at z = 4.5 (outside the corridor at z=0.5), but its neighbor-dependent
        // affected region reaches z=3..5... use z=2: affected region z=1..3, corridor margin 0.9
        var out = c.tick(input(w, at(0.7, 0.5), List.of(
                new WorldStateSource.BlockChange(5, 1, 2, 4, 0, 1, 6, 2, 3, 2, "neighbor")), true));
        assertEquals(NavigationExecutionController.State.STALE, c.state(), c.note());
        assertTrue(out.releaseInput());
    }

    @Test void neighborChangeFarFromPathStillContinues() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of(), true));
        w.bump(0, 0);
        var out = c.tick(input(w, at(0.7, 0.5), List.of(
                new WorldStateSource.BlockChange(5, 1, 12, 4, 0, 11, 6, 2, 13, 2, "neighbor")), true));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state(), c.note());
        assertFalse(out.releaseInput());
    }

    @Test void affectedRegionHelperCoversFaceNeighborsOnly() {
        var r = ChunkInvalidationRules.affectedRegion(5, 10, 5, true);
        assertTrue(r.contains(4, 10, 5));
        assertTrue(r.contains(6, 10, 5));
        assertTrue(r.contains(5, 11, 5));
        assertTrue(r.contains(5, 9, 5));
        assertTrue(r.contains(5, 10, 4));
        assertTrue(r.contains(5, 10, 6));
        var single = ChunkInvalidationRules.affectedRegion(5, 10, 5, false);
        assertTrue(single.contains(5, 10, 5));
        assertFalse(single.contains(4, 10, 5));
    }

    // ---- 3. change range completeness ----
    @Test void truncatedHistoryIsIncompleteAndStales() {
        WorldChangeLog log = new WorldChangeLog(3, -64, 319);
        long base = log.worldVersion();
        for (int i = 0; i < 5; i++) log.recordBlockChange(i, 1, 0, false);
        var range = log.range(base);
        assertFalse(range.complete());
        assertTrue(range.note().contains("truncated") || range.note().contains("gap"), range.note());
        assertNull(new WorldStateSource() {
            @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
            @Override public Shape3D collisionShapeAt(int x, int y, int z) { return null; }
            @Override public long environmentVersion() { return 1; }
            @Override public long chunkVersion(int x, int z) { return 0; }
            @Override public boolean reliableChunkVersions() { return true; }
            @Override public boolean supportsChangeTracking() { return true; }
            @Override public List<BlockChange> changesSince(long since) { return null; }
            @Override public int minY() { return -64; }
            @Override public int maxY() { return 319; }
        }.changesBetween(base).complete() ? List.of() : null);
    }

    @Test void completeRangeContainsEveryChangeOnce() {
        WorldChangeLog log = new WorldChangeLog(100, -64, 319);
        long base = log.worldVersion();
        log.recordBlockChange(1, 1, 0, false);
        log.recordChunkChange(0, 0, "chunk-refresh");
        log.recordBlockChange(2, 1, 0, true);
        var range = log.range(base);
        assertTrue(range.complete());
        assertEquals(base, range.fromVersion());
        assertEquals(log.worldVersion(), range.toVersion());
        assertEquals(3, range.changes().size());
        assertEquals(3, range.changes().stream().map(c -> c.version()).distinct().count());
        assertTrue(range.changes().get(1).kind().equals("chunk-refresh"));
    }

    @Test void futureVersionAndEmptyRangeAreHandledConservatively() {
        WorldChangeLog log = new WorldChangeLog(100, -64, 319);
        assertTrue(log.range(log.worldVersion()).complete());
        assertFalse(log.range(log.worldVersion() + 5).complete());
        log.recordBlockChange(1, 1, 0, false);
        long base = log.worldVersion();
        assertTrue(log.range(base).complete());
        assertEquals(0, log.range(base).changes().size());
    }

    @Test void worldResetClearsHistoryAndVersions() {
        WorldChangeLog log = new WorldChangeLog(100, -64, 319);
        long base = log.worldVersion();
        log.recordBlockChange(1, 1, 0, false);
        long v1 = log.chunkVersion(0, 0);
        assertTrue(v1 > 0);
        log.reset();
        assertTrue(log.chunkVersion(0, 0) == 0);
        assertFalse(log.range(base).complete(), "reset invalidates old baseline");
        assertTrue(log.range(log.worldVersion()).complete());
    }

    @Test void continuousChangesAllAppearInRange() {
        WorldChangeLog log = new WorldChangeLog(100, -64, 319);
        long base = log.worldVersion();
        for (int i = 0; i < 20; i++) log.recordBlockChange(i, 1, 0, false);
        var range = log.range(base);
        assertTrue(range.complete());
        assertEquals(20, range.changes().size());
        var later = log.range(range.toVersion() - 5);
        assertTrue(later.complete());
        assertEquals(5, later.changes().size());
    }

    @Test void rangeMismatchInControllerInputStales() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of(), true));
        w.bump(0, 0);
        RegionVersion live = RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15);
        var bogus = new WorldStateSource.ChangeRange(1, 1, List.of(), true, "");
        var out = c.tick(new NavigationExecutionController.Input(at(0.7, 0.5), "world", "overworld",
                live, false, true, true, false, System.nanoTime(), List.of(), true, bogus));
        assertEquals(NavigationExecutionController.State.STALE, c.state(), c.note());
        assertTrue(out.releaseInput());
    }
}
