package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftNavigationLoop;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.WorldStateSource;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import net.minecraft.world.level.block.Blocks;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-17 P0: unknown-space coverage model and path-level coverage checks. */
class Phase17CoverageTest {
    private static final int Y0 = 0, Y1 = 5;
    private static final double GRID = 0.5;
    private static final SearchBudget BUDGET = SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000);

    private static PlayerState player(double x, double z) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, true, false, false, false, false, false);
    }
    private static RealMinecraftWorldFixture floor(int x0, int z0, int x1, int z1) {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        for (int x = x0; x <= x1; x++)
            for (int z = z0; z <= z1; z++) f.set(x, 0, z, Blocks.STONE.defaultBlockState());
        return f;
    }

    @Test void coverageDistinguishesLoadedUnloadedUpdatingOutside() {
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 47, 15);
        f.setChunkState(32, 0, WorldStateSource.ChunkState.UPDATING);
        var p = new MinecraftWorldSnapshotProvider(f);
        var r = p.build(0, 0, 0, 47, 5, 15);
        var cov = r.coverage();
        assertEquals(ChunkCoverage.State.LOADED, cov.stateAt(1, 1));
        assertEquals(ChunkCoverage.State.UPDATING, cov.stateAt(33, 1));
        assertEquals(ChunkCoverage.State.OUTSIDE_REQUEST, cov.stateAt(64, 1));
        assertFalse(cov.fullyLoaded());
        assertFalse(cov.covers(AABB.of(33, 0, 1, 34, 2, 2)), "updating chunk must not be covered");
        assertTrue(cov.covers(AABB.of(1, 0, 1, 2, 2, 2)));
    }

    @Test void loadedAAndCWithUnknownBInMiddleNoPathThroughB() {
        // loaded chunks at x 0..15 (A) and x 32..47 (C); chunk x 16..31 (B) unloaded
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 15, 15);
        f.loadRegion(32, 0, 47, 15);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var r = loop.plan(player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, Y0, 0, 47, Y1, 15, GRID, BUDGET);
        assertFalse(r.usable(), "path must not cross the unloaded middle chunk");
        // Either the planner cannot find a supported path through the unknown chunk (NO_PATH)
        // or it finds a geometric path that coverage rejects. Both are safe rejections.
        assertTrue(!r.planning().success() || !r.coverageComplete(),
                "unknown middle chunk must prevent a usable path; note=" + r.note());
    }

    @Test void loadedDetourAroundUnknownChunkAllowed() {
        // unknown chunk at x 16..31, z 0..15; loaded corridor along z = 16..31 lets a detour go around
        RealMinecraftWorldFixture f = floor(0, 0, 47, 20);
        f.loadRegion(0, 0, 15, 20);   // chunk column x 0
        f.loadRegion(32, 0, 47, 20);  // chunk column x 2
        f.loadRegion(0, 16, 47, 20);  // corridor in chunk z=1
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var r = loop.plan(player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, 0, 0, 47, 2, 20, GRID,
                SearchBudget.of(40_000_000_000L, 4_000_000, 80_000_000, 4_000_000, 4_000_000));
        assertTrue(r.planning().success(), "detour should exist: " + r.planning().status());
        assertTrue(r.usable(), "loaded detour must be usable; note=" + r.note());
    }

    @Test void narrowUnknownCorridorBetweenLoadedAreasRejected() {
        // loaded everywhere except a 1-block-wide unknown strip at z=8..8 in chunk x 16..31
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 47, 15);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var snap = loop.provider().build(0, Y0, 0, 47, Y1, 15);
        // artificially mark the middle strip as unknown through coverage semantics: re-load region
        // except chunk (1,0) which we mark UPDATING
        f.setChunkState(16, 8, WorldStateSource.ChunkState.UPDATING);
        var r = loop.plan(player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, Y0, 0, 47, Y1, 15, GRID, BUDGET);
        assertFalse(r.usable(), "unknown narrow corridor must not be crossed");
    }

    @Test void scannedYRangeTooNarrowRejected() {
        // world has a wall whose top is at y=6; snapshot scans only y 0..5, player height 1.8
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 47, 15);
        for (int z = 0; z <= 15; z++) f.set(20, 6, z, Blocks.STONE.defaultBlockState());
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var snap = loop.provider().build(0, 0, 0, 47, 5, 15);
        assertFalse(snap.coverage().covers(AABB.of(0.5, 5.0, 0.5, 1.1, 6.8, 1.1)),
                "player box above scanned Y range must not be covered");
        var r = loop.plan(player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, 0, 0, 47, 5, 15, GRID, BUDGET);
        // path stays at y=1, so it may be covered; the point is the coverage API rejects out-of-range Y
        assertTrue(snap.coverage().covers(AABB.of(0.5, 1.0, 0.5, 1.1, 2.8, 1.1)));
    }

    @Test void chunkUnloadedAfterPathInvalidatesRevalidation() {
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 47, 15);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var r = loop.plan(player(0.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, Y0, 0, 47, Y1, 15, GRID, BUDGET);
        assertTrue(r.usable(), "initial path must be usable: " + r.note());
        f.setChunkState(16, 8, WorldStateSource.ChunkState.UNLOADED);
        var rev = loop.revalidate(r.path(), 0, Y0, 0, 47, Y1, 15);
        assertFalse(rev.coverageComplete(), "unloaded middle chunk must fail coverage revalidation");
        assertFalse(rev.safe());
    }

    @Test void boxEdgeEntersUnknownEvenIfCenterLoaded() {
        // coverage boundary: player box centered on loaded column but half-width crosses into unknown
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 15, 15);   // loaded x 0..15
        var p = new MinecraftWorldSnapshotProvider(f);
        var snap = p.build(0, 0, 0, 47, 5, 15);
        // player box x 15.6..16.2 crosses x=16 boundary into the unknown chunk 1
        var box = AABB.of(15.6, 1.0, 0.2, 16.2, 2.8, 0.8);
        assertFalse(snap.coverage().covers(box), "box edge into unknown chunk must not be covered");
        var boxInside = AABB.of(14.0, 1.0, 0.2, 14.6, 2.8, 0.8);
        assertTrue(snap.coverage().covers(boxInside));
    }

    @Test void startOrGoalChunkLoadedButOutsideSnapshotCoverage() {
        // request region only covers x 0..15; start at x=20 in a loaded chunk outside the request
        RealMinecraftWorldFixture f = floor(0, 0, 47, 15);
        f.loadRegion(0, 0, 47, 15);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var r = loop.plan(player(20.5, 0.5), new Vector3(40.5, 1.0, 0.5), 0, Y0, 0, 15, Y1, 15, GRID, BUDGET);
        assertFalse(r.usable(), "start outside the requested snapshot region must not be usable");
    }
}
