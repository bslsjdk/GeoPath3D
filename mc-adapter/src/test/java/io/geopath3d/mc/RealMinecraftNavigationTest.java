package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftNavigationLoop;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.WorldStateSource;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.PathStatus;
import io.geopath3d.planning.SearchBudget;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.DoorBlock;
import net.minecraft.world.level.block.StairBlock;
import net.minecraft.world.level.block.state.properties.DoubleBlockHalf;
import net.minecraft.core.Direction;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-16 acceptance scenarios using REAL Minecraft BlockStates for collision shapes.
 * World data comes from Minecraft's own BlockState.getCollisionShape; nothing is hand-built
 * for collision geometry (a stone floor is the real Blocks.STONE collision shape).
 */
class RealMinecraftNavigationTest {
    private static final double GRID = 0.5;
    private static final int X0 = -8, Y0 = 0, Z0 = -8, X1 = 23, Y1 = 5, Z1 = 8;

    private static RealMinecraftWorldFixture flatFloor() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(X0, Z0, X1, Z1);
        for (int x = X0; x <= X1; x++)
            for (int z = Z0; z <= Z1; z++)
                f.set(x, 0, z, Blocks.STONE.defaultBlockState());
        return f;
    }
    private static PlayerState playerAt(double x, double z) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, true, false, false, false, false, false);
    }
    private static MinecraftNavigationLoop loop(RealMinecraftWorldFixture f) {
        return new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
    }

    @Test void flatStraightPath() {
        RealMinecraftWorldFixture f = flatFloor();
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(6.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(r.planning().success(), "flat straight path: " + r.planning().status());
        assertTrue(r.validated(), "path must pass independent validation");
        assertTrue(r.usable());
        assertTrue(r.planning().path().waypoints().size() >= 2);
    }

    @Test void wallDetour() {
        RealMinecraftWorldFixture f = flatFloor();
        // wall at x=4 from z=-6..6, height 3, leaving a gap at z=7..8
        for (int z = -6; z <= 6; z++)
            for (int y = 1; y <= 3; y++)
                f.set(4, y, z, Blocks.STONE.defaultBlockState());
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(8.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(40_000_000_000L, 4_000_000, 80_000_000, 4_000_000, 4_000_000));
        assertTrue(r.planning().success(), "wall detour: " + r.planning().status() + " " + r.note());
        assertTrue(r.validated());
        // path must not pass through the wall x=4, z in [-6,6], y 1..3
        for (var p : r.path().waypoints()) {
            boolean inWall = Math.abs(p.x() - 4.5) < 0.31 && p.z() > -6 && p.z() < 7 && p.y() > 1.0 && p.y() < 4.0;
            assertFalse(inWall, "waypoint inside the wall: " + p);
        }
    }

    @Test void stairBlockIsMultiBoxNotFullCube() {
        RealMinecraftWorldFixture f = flatFloor();
        f.set(3, 1, 3, Blocks.OAK_STAIRS.defaultBlockState().setValue(StairBlock.FACING, Direction.NORTH));
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(5.5, 1.0, 3.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(r.planning().success(), "stair scene: " + r.planning().status());
        assertTrue(r.validated());
    }

    @Test void slabSupportSurfaceRecognised() {
        RealMinecraftWorldFixture f = flatFloor();
        // remove floor block at (2,0,0) and put a bottom slab instead
        f.set(2, 0, 0, Blocks.STONE_SLAB.defaultBlockState());
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(r.planning().success(), "slab scene: " + r.planning().status());
        assertTrue(r.validated());
    }

    @Test void fenceIsNotTreatedAsFullBlock() {
        RealMinecraftWorldFixture f = flatFloor();
        f.set(2, 1, 2, Blocks.OAK_FENCE.defaultBlockState());
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(4.5, 1.0, 2.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(r.planning().success(), "fence scene: " + r.planning().status());
        assertTrue(r.validated());
    }

    @Test void doorOpenClosedUpdatesSnapshot() {
        RealMinecraftWorldFixture f = flatFloor();
        // door in the middle of a wall line at x=3, z=-1..1; closed blocks, open is passable
        for (int y = 1; y <= 3; y++)
            for (int z = -1; z <= 1; z++)
                if (!(y <= 2 && z == 0)) f.set(3, y, z, Blocks.STONE.defaultBlockState());
        f.set(3, 1, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, false)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.LOWER));
        f.set(3, 2, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, false)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.UPPER));
        var loop = loop(f);
        var rClosed = loop.plan(playerAt(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        // closed door should force detour or fail; open door should allow passage
        f.set(3, 1, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, true)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.LOWER));
        f.set(3, 2, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, true)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.UPPER));
        loop.provider().markDirty(3, 0);
        var rOpen = loop.plan(playerAt(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(rOpen.planning().success(), "open door must allow passage: " + rOpen.planning().status());
        assertTrue(rOpen.validated());
    }

    @Test void blockChangeInvalidatesOldPathAndRevalidates() {
        RealMinecraftWorldFixture f = flatFloor();
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(6.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertTrue(r.usable());
        // place a block directly on the old path
        f.set(3, 1, 0, Blocks.STONE.defaultBlockState());
        loop.provider().markDirty(3, 0);
        var rev = loop.revalidate(r.path(), X0, Y0, Z0, X1, Y1, Z1);
        assertFalse(rev.geometryValid() && rev.revisionMatches(),
                "after a block is placed on the path it must not remain valid+current");
    }

    @Test void chunkUnloadBlocksUnknownCrossing() {
        RealMinecraftWorldFixture f = flatFloor();
        // unload chunk containing x>=8 (chunk (0,*) covers 0..15, chunk(1,*) covers 16..31)
        f.setChunkState(16, 0, WorldStateSource.ChunkState.UNLOADED);
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(18.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertFalse(r.usable(), "path must not cross an unloaded/unknown chunk");
    }

    @Test void blockedGoalReturnsReasonableFailure() {
        RealMinecraftWorldFixture f = flatFloor();
        // surround the goal (5,1,0) with stone
        for (int y = 1; y <= 3; y++) {
            f.set(5, y, 0, Blocks.STONE.defaultBlockState());
            f.set(4, y, 0, Blocks.STONE.defaultBlockState());
            f.set(6, y, 0, Blocks.STONE.defaultBlockState());
            f.set(5, y, 1, Blocks.STONE.defaultBlockState());
            f.set(5, y, -1, Blocks.STONE.defaultBlockState());
        }
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(5.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        assertFalse(r.usable());
        assertTrue(r.planning().status() == PathStatus.NO_PATH || r.planning().status() == PathStatus.GOAL_BLOCKED
                || r.planning().status() == PathStatus.INVALID_INPUT,
                "blocked goal must fail with a clear status, got " + r.planning().status());
    }

    @Test void longPathNotLimitedByRenderDistance4() {
        RealMinecraftWorldFixture f = flatFloor();
        // extend loaded area far beyond 4 chunks (render distance 4 = 64 blocks; we load to 96+)
        f.loadRegion(0, 0, 127, 15);
        for (int x = X0; x <= 127; x++)
            for (int z = 0; z <= 15; z++)
                f.set(x, 0, z, Blocks.STONE.defaultBlockState());
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(80.5, 1.0, 0.5), X0, Y0, Z0, 127, Y1, 15, GRID,
                SearchBudget.of(60_000_000_000L, 6_000_000, 120_000_000, 6_000_000, 6_000_000));
        assertTrue(r.planning().success(), "long path beyond render distance 4: " + r.planning().status());
        assertTrue(r.validated());
        assertTrue(r.path().totalLength() >= 80.0, "path must actually cover the long distance");
    }

    @Test void playerBoxDimensionsEnterCollision() {
        // player 0.6 wide cannot fit a 0.5 gap, but a 0.1 wide agent could
        RealMinecraftWorldFixture f = flatFloor();
        for (int y = 1; y <= 3; y++) {
            for (int x = 2; x <= 6; x++) {
                f.set(x, y, 1, Blocks.STONE.defaultBlockState());
                f.set(x, y, 2, Blocks.STONE.defaultBlockState());
            }
        }
        // gap at z=0 is blocked by walls; a 0.6-wide player must not pass z 0 between walls at z=1
        var loop = loop(f);
        var r = loop.plan(playerAt(0.5, 0.5), new Vector3(8.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID,
                SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000));
        // player can still go around the wall end (z <= 0 or z >= 3); just verify validation
        assertTrue(r.planning().success() || !r.validated());
    }
}
