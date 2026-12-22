package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.ValidationResult;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-19 section 7: execution continues through unrelated world churn, stops on corridor impact. */
class Phase19CorridorExecutionTest {
    static final class W implements WorldStateSource {
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        long env = 1;
        long changes = 1;
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void bump(int cx, int cz) { versions.computeIfAbsent(ck(cx, cz), k -> new AtomicLong()).incrementAndGet(); env++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return null; }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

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

    private static NavigationExecutionController.Input input(W w, PlayerState p, List<WorldStateSource.BlockChange> changes) {
        return new NavigationExecutionController.Input(p, "world", "overworld",
                RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15),
                false, true, true, false, System.nanoTime(), changes, true);
    }

    @Test void unrelatedBlockChangeInSameChunkDoesNotStaleExecution() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of()));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        w.bump(0, 0); // version bump somewhere in the chunk
        // change recorded far from the path corridor (z = 12)
        var out = c.tick(input(w, at(0.7, 0.5), List.of(new WorldStateSource.BlockChange(5, 1, 12, 2))));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state(), c.note());
        assertFalse(out.releaseInput());
    }

    @Test void corridorBlockChangeStalesExecution() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of()));
        w.bump(0, 0);
        var out = c.tick(input(w, at(0.7, 0.5), List.of(new WorldStateSource.BlockChange(5, 1, 0, 2))));
        assertEquals(NavigationExecutionController.State.STALE, c.state());
        assertTrue(out.releaseInput());
        assertTrue(c.note().contains("corridor"), c.note());
    }

    @Test void missingChangeRecordsAreConservative() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of()));
        w.bump(0, 0);
        var out = c.tick(new NavigationExecutionController.Input(at(0.7, 0.5), "world", "overworld",
                RegionVersion.capture(w, "world", "overworld", 0, 0, 15, 15),
                false, true, true, false, System.nanoTime(), null, false));
        assertEquals(NavigationExecutionController.State.STALE, c.state());
        assertTrue(out.releaseInput());
    }

    @Test void unrelatedChangeAdoptedThenLaterCorridorChangeStillStales() {
        W w = new W();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w));
        c.tick(input(w, at(0.5, 0.5), List.of()));
        w.bump(0, 0);
        c.tick(input(w, at(0.7, 0.5), List.of(new WorldStateSource.BlockChange(5, 1, 12, 2))));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        // another change inside the corridor (cumulative baseline adopted) must still stale
        w.bump(0, 0);
        c.tick(input(w, at(0.9, 0.5), List.of(new WorldStateSource.BlockChange(6, 1, 12, 2),
                new WorldStateSource.BlockChange(6, 1, 0, 3))));
        assertEquals(NavigationExecutionController.State.STALE, c.state(), c.note());
    }
}
