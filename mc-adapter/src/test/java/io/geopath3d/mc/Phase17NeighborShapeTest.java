package io.geopath3d.mc;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.DoorBlock;
import net.minecraft.world.level.block.FenceBlock;
import net.minecraft.world.level.block.StairBlock;
import net.minecraft.world.level.block.TrapDoorBlock;
import net.minecraft.world.level.block.WallBlock;
import net.minecraft.world.level.block.state.properties.DoubleBlockHalf;
import net.minecraft.world.level.block.state.properties.BooleanProperty;
import net.minecraft.world.phys.shapes.CollisionContext;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-17: neighbor-dependent collision shapes evaluated through the REAL Minecraft API with
 * the fixture's multi-block BlockGetter (neighbors are real states, not all air).
 * Still not a running Fabric client - official API fixture only.
 */
class Phase17NeighborShapeTest {
    private static Shape3D shape(RealMinecraftWorldFixture f, int x, int y, int z) {
        return MinecraftVoxelShapeAdapter.shapeAt(f.new MultiBlockLevel(f),
                new BlockPos(x, y, z), CollisionContext.empty());
    }

    @Test void connectedFencesExtendIntoArms() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(0, 0, 0, Blocks.OAK_FENCE.defaultBlockState());
        Shape3D isolated = shape(f, 0, 0, 0);
        AABB iso = isolated.localBounds();
        assertEquals(0.25, iso.sizeX(), 1e-9, "isolated fence post is 0.25 wide");

        f.set(1, 0, 0, Blocks.OAK_FENCE.defaultBlockState());
        Shape3D connected = shape(f, 0, 0, 0);
        AABB conn = connected.localBounds();
        assertTrue(conn.maxX() > iso.maxX() + 0.1,
                "connected fence must extend an arm toward the neighbor: " + conn);
        // neighbor fence is now connected too
        Shape3D other = shape(f, 1, 0, 0);
        assertTrue(other.localBounds().minX() < 1.375,
                "neighbor fence extends an arm toward the first (isolated post starts at 1.375): "
                        + other.localBounds());
    }

    @Test void wallConnectsInDifferentDirections() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(0, 0, 0, Blocks.COBBLESTONE_WALL.defaultBlockState());
        AABB iso = shape(f, 0, 0, 0).localBounds();
        f.set(0, 0, 1, Blocks.COBBLESTONE_WALL.defaultBlockState()); // +z neighbor
        AABB conn = shape(f, 0, 0, 0).localBounds();
        assertTrue(conn.maxZ() > iso.maxZ() + 0.1,
                "wall must extend toward a +z neighbor: " + conn);
    }

    @Test void stairCornerShapesChangeWithNeighbors() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(0, 0, 0, Blocks.OAK_STAIRS.defaultBlockState()
                .setValue(StairBlock.FACING, Direction.NORTH));
        Shape3D straight = shape(f, 0, 0, 0);
        // A stair at (0,0,1) facing EAST (perpendicular) forms a corner shape with the
        // NORTH-facing stair at (0,0,0). The union bounds stay 1x1x1; the CHILD BOXES change.
        f.set(0, 0, 1, Blocks.OAK_STAIRS.defaultBlockState()
                .setValue(StairBlock.FACING, Direction.EAST));
        Shape3D corner = shape(f, 0, 0, 0);
        assertNotNull(straight); assertNotNull(corner);
        assertEquals(2, ((io.geopath3d.geometry.CompoundShape) straight).size());
        assertEquals(3, ((io.geopath3d.geometry.CompoundShape) corner).size(),
                "stair corner must add a child box (3 vs 2)");
    }

    @Test void doorStateChangesWithNeighbors() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(0, 0, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, false)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.LOWER));
        f.set(0, 1, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, false)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.UPPER));
        Shape3D closed = shape(f, 0, 0, 0);
        f.set(0, 0, 0, Blocks.OAK_DOOR.defaultBlockState().setValue(DoorBlock.OPEN, true)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.LOWER));
        Shape3D open = shape(f, 0, 0, 0);
        assertNotEquals(closed.localBounds(), open.localBounds(),
                "opening the door must change the collision shape");
    }

    @Test void trapdoorStateChanges() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(0, 0, 0, Blocks.OAK_TRAPDOOR.defaultBlockState().setValue(TrapDoorBlock.OPEN, false));
        Shape3D closed = shape(f, 0, 0, 0);
        f.set(0, 0, 0, Blocks.OAK_TRAPDOOR.defaultBlockState().setValue(TrapDoorBlock.OPEN, true));
        Shape3D open = shape(f, 0, 0, 0);
        assertEquals(0.1875, closed.localBounds().maxY(), 1e-9);
        assertTrue(open.localBounds().maxY() > 0.5, "open trapdoor stands vertical");
    }

    @Test void blockUpdateChangesCollisionShape() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.set(5, 0, 5, Blocks.STONE.defaultBlockState());
        AABB before = shape(f, 5, 0, 5).localBounds();
        assertEquals(1.0, before.sizeY(), 1e-9);
        f.set(5, 0, 5, Blocks.STONE_SLAB.defaultBlockState());
        AABB after = shape(f, 5, 0, 5).localBounds();
        assertEquals(0.5, after.sizeY(), 1e-9, "replacing stone with a slab changes the shape");
        f.set(5, 0, 5, Blocks.AIR.defaultBlockState());
        assertNull(shape(f, 5, 0, 5), "removing the block removes the collision shape");
    }
}
