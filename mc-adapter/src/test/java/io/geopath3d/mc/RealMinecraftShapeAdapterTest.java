package io.geopath3d.mc;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import net.minecraft.SharedConstants;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.server.Bootstrap;
import net.minecraft.world.level.EmptyBlockGetter;
import net.minecraft.world.level.block.*;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.block.state.properties.*;
import net.minecraft.world.phys.shapes.CollisionContext;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-16: REAL Minecraft API shape extraction (not FakeBlocks).
 * Uses the official 1.21.1 classes: BlockState.getCollisionShape -> VoxelShape.toAabbs().
 */
class RealMinecraftShapeAdapterTest {
    @BeforeAll static void boot() {
        SharedConstants.tryDetectVersion();
        Bootstrap.bootStrap();
    }

    private static Shape3D shapeOf(BlockState state, int x, int y, int z) {
        // one-block BlockGetter returning the given state at the target position
        var level = new net.minecraft.world.level.BlockGetter() {
            @Override public BlockState getBlockState(BlockPos p) {
                return p.equals(new BlockPos(x, y, z)) ? state : Blocks.AIR.defaultBlockState();
            }
            @Override public net.minecraft.world.level.material.FluidState getFluidState(BlockPos p) {
                return net.minecraft.world.level.material.Fluids.EMPTY.defaultFluidState();
            }
            @Override public net.minecraft.world.level.block.entity.BlockEntity getBlockEntity(BlockPos p) {
                return null;
            }
            @Override public int getMinBuildHeight() { return -64; }
            @Override public int getHeight() { return 384; }
        };
        return MinecraftVoxelShapeAdapter.shapeAt(level, new BlockPos(x, y, z), CollisionContext.empty());
    }

    @Test void fullCube() {
        Shape3D s = shapeOf(Blocks.STONE.defaultBlockState(), 0, 0, 0);
        assertTrue(s instanceof BoxShape);
        AABB b = s.localBounds();
        assertEquals(0, b.minX(), 1e-12); assertEquals(1, b.maxX(), 1e-12);
        assertEquals(0, b.minY(), 1e-12); assertEquals(1, b.maxY(), 1e-12);
    }

    @Test void bottomAndTopSlab() {
        Shape3D bottom = shapeOf(Blocks.STONE_SLAB.defaultBlockState()
                .setValue(SlabBlock.TYPE, SlabType.BOTTOM), 0, 0, 0);
        assertEquals(0.5, bottom.localBounds().maxY(), 1e-12);
        Shape3D top = shapeOf(Blocks.STONE_SLAB.defaultBlockState()
                .setValue(SlabBlock.TYPE, SlabType.TOP), 0, 0, 0);
        assertEquals(0.5, top.localBounds().minY(), 1e-12);
        assertEquals(1.0, top.localBounds().maxY(), 1e-12);
    }

    @Test void fourDirectionStairsKeepBothBoxes() {
        for (Direction d : Direction.Plane.HORIZONTAL) {
            BlockState st = Blocks.OAK_STAIRS.defaultBlockState().setValue(StairBlock.FACING, d);
            Shape3D s = shapeOf(st, 0, 0, 0);
            assertTrue(s instanceof CompoundShape, "stair must be multi-box for " + d);
            CompoundShape c = (CompoundShape) s;
            assertEquals(2, c.size(), "stair has 2 boxes for " + d);
        }
    }

    @Test void fenceAndWallAreNotFullCubes() {
        Shape3D fence = shapeOf(Blocks.OAK_FENCE.defaultBlockState(), 0, 0, 0);
        assertNotNull(fence);
        AABB fb = fence.localBounds();
        assertTrue(fb.maxY() > 1.0, "fence collision extends above a full block");
        assertTrue(fb.sizeX() < 1.0 && fb.sizeZ() < 1.0, "isolated fence post is narrower than a block");
        Shape3D wall = shapeOf(Blocks.COBBLESTONE_WALL.defaultBlockState(), 0, 0, 0);
        assertTrue(wall.localBounds().maxY() > 1.0, "wall collision extends above a full block");
    }

    @Test void doorOpenAndClosedDiffer() {
        BlockState closed = Blocks.OAK_DOOR.defaultBlockState()
                .setValue(DoorBlock.OPEN, false)
                .setValue(DoorBlock.HALF, DoubleBlockHalf.LOWER);
        BlockState open = closed.setValue(DoorBlock.OPEN, true);
        Shape3D c = shapeOf(closed, 0, 0, 0);
        Shape3D o = shapeOf(open, 0, 0, 0);
        assertNotNull(c); assertNotNull(o);
        assertNotEquals(c.localBounds().sizeX(), o.localBounds().sizeX(), 1e-9,
                "open/closed door must produce different collision geometry");
    }

    @Test void trapdoorOpenClosed() {
        BlockState closed = Blocks.OAK_TRAPDOOR.defaultBlockState().setValue(TrapDoorBlock.OPEN, false);
        BlockState open = closed.setValue(TrapDoorBlock.OPEN, true);
        Shape3D c = shapeOf(closed, 0, 0, 0);
        Shape3D o = shapeOf(open, 0, 0, 0);
        assertEquals(0.1875, c.localBounds().maxY(), 1e-12);
        assertEquals(0.8125, o.localBounds().minZ(), 1e-12);
    }

    @Test void partialHeightAndEmpty() {
        Shape3D snow = shapeOf(Blocks.SNOW.defaultBlockState().setValue(SnowLayerBlock.LAYERS, 3), 0, 0, 0);
        assertEquals(0.25, snow.localBounds().maxY(), 1e-12);
        Shape3D air = shapeOf(Blocks.AIR.defaultBlockState(), 0, 0, 0);
        assertNull(air, "empty collision shape must map to null, not a zero box");
    }

    @Test void worldOffsetAppliedExactlyOnce() {
        Shape3D s = shapeOf(Blocks.STONE.defaultBlockState(), 10, 20, 30);
        AABB b = s.localBounds();
        assertEquals(10, b.minX(), 1e-12); assertEquals(11, b.maxX(), 1e-12);
        assertEquals(20, b.minY(), 1e-12); assertEquals(30, b.minZ(), 1e-12);
    }

    @Test void invalidCoordinatesRejected() {
        assertThrows(IllegalArgumentException.class, () ->
                MinecraftVoxelShapeAdapter.shapeAt(EmptyBlockGetter.INSTANCE,
                        new BlockPos(40_000_000, 0, 0), CollisionContext.empty()));
    }
}
