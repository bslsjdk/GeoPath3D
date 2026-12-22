package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.WorldStateSource;

import io.geopath3d.environment.EnvironmentSnapshot;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.SlabBlock;
import net.minecraft.world.level.block.state.properties.SlabType;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-16: snapshot provider semantics with real Minecraft BlockStates. */
class RealMinecraftSnapshotTest {

    @Test void loadedAirIsFreeButUnloadedIsUnknown() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);              // chunk (0,0) loaded, all air
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var r = p.build(0, 0, 0, 31, 3, 15);      // spans loaded chunk (0,0) and unloaded chunk (1,0)
        assertEquals(256, r.loadedColumns());
        assertEquals(256, r.unknownColumns());
        assertFalse(r.fullyLoaded(), "unloaded chunk must be reported as unknown, not air");
        // PHASE-17: bounds is the requested region; topology is in coverage, not an enclosing AABB.
        assertEquals(0, r.loadedBounds().minX(), 1e-12);
        assertEquals(32, r.loadedBounds().maxX(), 1e-12);
        assertTrue(r.snapshot().objectCount() == 0, "air has no collision objects");
        // unknown columns are inside the bounds but NOT covered
        assertFalse(r.coverage().covers(io.geopath3d.geometry.AABB.of(20, 0, 0, 21, 2, 1)),
                "a box over an unloaded chunk must not be covered");
        assertTrue(r.coverage().covers(io.geopath3d.geometry.AABB.of(1, 0, 1, 2, 2, 2)),
                "a box over a loaded chunk is covered");
    }

    @Test void blockChangeIncrementalUpdate() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var r1 = p.build(0, 0, 0, 15, 3, 15);
        assertEquals(0, r1.snapshot().objectCount());
        long rev1 = r1.snapshot().revision();
        // place a stone block in chunk (0,0); mark only that chunk dirty
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        p.markDirty(5, 5);
        var r2 = p.build(0, 0, 0, 15, 3, 15);
        assertEquals(1, r2.snapshot().objectCount(), "block change must appear after incremental rebuild");
        assertTrue(r2.snapshot().revision() > rev1, "revision must advance on content change");
        // no change -> revision stays
        var r3 = p.build(0, 0, 0, 15, 3, 15);
        assertEquals(r2.snapshot().revision(), r3.snapshot().revision(), "unchanged content must not bump revision");
    }

    @Test void chunkUnloadRemovesCollisionAndMarksUnknown() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(5, 0, 5, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var r1 = p.build(0, 0, 0, 15, 2, 15);
        assertEquals(1, r1.snapshot().objectCount());
        f.setChunkState(5, 5, WorldStateSource.ChunkState.UNLOADED);
        var r2 = p.build(0, 0, 0, 15, 2, 15);
        assertEquals(0, r2.snapshot().objectCount(), "unloaded chunk must not keep stale collision");
        assertFalse(r2.fullyLoaded());
        assertEquals(0, r2.loadedColumns());
    }

    @Test void slabTopSurfaceIsHalfHeight() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(3, 0, 3, Blocks.STONE_SLAB.defaultBlockState().setValue(SlabBlock.TYPE, SlabType.BOTTOM));
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var r = p.build(0, 0, 0, 15, 2, 15);
        assertEquals(1, r.snapshot().objectCount());
        var b = r.snapshot().objects().iterator().next().worldBounds();
        assertEquals(0.5, b.maxY(), 1e-12, "bottom slab top is 0.5, not a full block");
    }
}
