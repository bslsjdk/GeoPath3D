package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.WorldStateSource;

import io.geopath3d.geometry.AABB;
import net.minecraft.world.level.block.Blocks;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-17 P1: snapshot cache correctness (height range, per-chunk invalidation, content hash). */
class Phase17CacheTest {

    @Test void heightRangeExtensionIncludesObstacleOutsideOldCache() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(5, 10, 5, Blocks.STONE.defaultBlockState()); // obstacle at y=10
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var narrow = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, narrow.snapshot().objectCount(), "narrow scan y0..5 must not see y=10");
        // widen the scan range; the cache from y0..5 must not hide the y=10 obstacle
        var wide = p.build(0, 0, 0, 15, 20, 15);
        assertEquals(1, wide.snapshot().objectCount(), "widening Y must include the previously unscanned obstacle");
        assertEquals(10, wide.snapshot().objects().iterator().next().worldBounds().minY(), 1e-12);
        // shrink back: snapshot filtered to y0..5, coverage reports actual scanned range
        var shrink = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, shrink.snapshot().objectCount());
        assertEquals(5, shrink.coverage().scanMaxY());
    }

    @Test void singleChunkChangeRescansOnlyThatChunk() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 31, 15); // chunks (0,0) and (1,0)
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        p.build(0, 0, 0, 31, 5, 15);
        int scansAfterFirst = p.chunkScanCount();
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState()); // change in chunk (0,0)
        p.resetCounters();
        var r = p.build(0, 0, 0, 31, 5, 15);
        assertEquals(1, r.snapshot().objectCount());
        assertEquals(1, p.chunkScanCount(), "only the changed chunk must be rescanned");
        assertEquals(1, p.chunkRebuildCount());
    }

    @Test void stateTransitionsRescanCorrectly() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var r1 = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, r1.snapshot().objectCount());
        // UPDATING: unknown, collision removed
        f.setChunkState(5, 5, WorldStateSource.ChunkState.UPDATING);
        var r2 = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, r2.snapshot().objectCount(), "updating chunk is unknown, not stale data");
        assertEquals(ChunkCoverage.State.UPDATING, r2.coverage().stateAt(5, 5));
        // back to LOADED: shape comes back
        f.setChunkState(5, 5, WorldStateSource.ChunkState.LOADED);
        var r3 = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, r3.snapshot().objectCount());
        // UNLOADED then LOADED
        f.setChunkState(5, 5, WorldStateSource.ChunkState.UNLOADED);
        var r4 = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, r4.snapshot().objectCount());
        assertEquals(ChunkCoverage.State.UNLOADED, r4.coverage().stateAt(5, 5));
    }

    @Test void unreliableChunkVersionsFallBackToGlobalInvalidation() {
        // a source that reports reliableChunkVersions=false must be conservatively rescanned
        RealMinecraftWorldFixture base = new RealMinecraftWorldFixture();
        base.loadRegion(0, 0, 31, 15);
        WorldStateSource unreliable = new WorldStateSource() {
            @Override public ChunkState chunkState(int x, int z) { return base.chunkState(x, z); }
            @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return base.collisionShapeAt(x, y, z); }
            @Override public long environmentVersion() { return base.environmentVersion(); }
            @Override public long chunkVersion(int x, int z) { return 0; }
            @Override public boolean reliableChunkVersions() { return false; }
            @Override public int minY() { return base.minY(); }
            @Override public int maxY() { return base.maxY(); }
        };
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(unreliable);
        p.build(0, 0, 0, 31, 5, 15);
        base.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        p.resetCounters();
        var r = p.build(0, 0, 0, 31, 5, 15);
        assertEquals(1, r.snapshot().objectCount(), "conservative fallback must pick up the change");
        assertEquals(2, p.chunkScanCount(), "no reliable per-chunk version -> all cached chunks rescanned");
    }

    @Test void contentHashDetectsGeometryChangeWithSamePartialBounds() {
        // two compounds with identical union bounds but different child geometry
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var base = p.build(0, 0, 0, 15, 5, 15);
        long rev0 = base.snapshot().revision();
        // place a stair (compound, 2 boxes) vs a slab (1 box): same overall footprint, different shape
        f.set(3, 0, 3, Blocks.STONE_SLAB.defaultBlockState());
        var slab = p.build(0, 0, 0, 15, 5, 15);
        long revSlab = slab.snapshot().revision();
        assertTrue(revSlab > rev0, "revision must change when a shape appears");
        f.set(3, 0, 3, Blocks.OAK_STAIRS.defaultBlockState());
        var stair = p.build(0, 0, 0, 15, 5, 15);
        assertTrue(stair.snapshot().revision() > revSlab,
                "revision must change when geometry changes (slab -> stair)");
    }
}

/** PHASE-18 regression: dirty invalidation must not keep stale shapes when chunkVersion is unchanged. */
class Phase18DirtyInvalidationTest {
    /** A source whose chunkVersion never changes (simulates a source that cannot observe edits). */
    private static final class StaleVersionSource implements WorldStateSource {
        final RealMinecraftWorldFixture f;
        StaleVersionSource(RealMinecraftWorldFixture f) { this.f = f; }
        @Override public ChunkState chunkState(int x, int z) { return f.chunkState(x, z); }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return f.collisionShapeAt(x, y, z); }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 1; } // constant
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return f.minY(); }
        @Override public int maxY() { return f.maxY(); }
    }

    @Test void removedBlockDisappearsEvenWhenChunkVersionUnchanged() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(new StaleVersionSource(f));
        var first = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, first.snapshot().objectCount(), "stone present initially");
        // caller removes the stone, source still reports the same chunkVersion
        f.set(5, 1, 5, Blocks.AIR.defaultBlockState());
        p.markDirty(5, 5);
        var second = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, second.snapshot().objectCount(),
                "removed block must disappear after markDirty even with unchanged chunkVersion");
    }

    @Test void markAllDirtyInvalidatesAcrossWorldSwapWithSameCoordinatesAndVersion() {
        RealMinecraftWorldFixture worldA = new RealMinecraftWorldFixture();
        worldA.loadRegion(0, 0, 15, 15);
        worldA.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(new StaleVersionSource(worldA));
        var a = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, a.snapshot().objectCount());

        // New world, same coordinates, same constant version, different content (no stone)
        RealMinecraftWorldFixture worldB = new RealMinecraftWorldFixture();
        worldB.loadRegion(0, 0, 15, 15);
        WorldStateSource sourceB = new StaleVersionSource(worldB);
        // switch the provider's source via a delegating wrapper so the same provider instance is used
        java.util.concurrent.atomic.AtomicReference<WorldStateSource> current =
                new java.util.concurrent.atomic.AtomicReference<>(new StaleVersionSource(worldA));
        MinecraftWorldSnapshotProvider q = new MinecraftWorldSnapshotProvider(new WorldStateSource() {
            @Override public ChunkState chunkState(int x, int z) { return current.get().chunkState(x, z); }
            @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return current.get().collisionShapeAt(x, y, z); }
            @Override public long environmentVersion() { return current.get().environmentVersion(); }
            @Override public long chunkVersion(int x, int z) { return current.get().chunkVersion(x, z); }
            @Override public boolean reliableChunkVersions() { return current.get().reliableChunkVersions(); }
            @Override public int minY() { return current.get().minY(); }
            @Override public int maxY() { return current.get().maxY(); }
        });
        var qa = q.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, qa.snapshot().objectCount(), "world A stone visible");
        current.set(sourceB);
        q.markAllDirty();
        var qb = q.build(0, 0, 0, 15, 5, 15);
        assertEquals(0, qb.snapshot().objectCount(),
                "after markAllDirty, new world with same coords/version must not reuse old shapes");
    }

    @Test void markAllDirtyForcesRescanOfEveryCachedChunk() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 31, 15);
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        p.build(0, 0, 0, 31, 5, 15);
        f.set(5, 1, 5, Blocks.AIR.defaultBlockState());
        p.resetCounters();
        p.markAllDirty();
        var r = p.build(0, 0, 0, 31, 5, 15);
        assertEquals(0, r.snapshot().objectCount());
        assertEquals(2, p.chunkScanCount(), "both cached chunks rescanned after markAllDirty");
    }

    @Test void heightExtensionStillKeepsValidOldEntriesWhenContentUnchanged() {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(0, 0, 15, 15);
        f.set(5, 1, 5, Blocks.STONE.defaultBlockState());
        f.set(6, 10, 6, Blocks.STONE.defaultBlockState());
        MinecraftWorldSnapshotProvider p = new MinecraftWorldSnapshotProvider(f);
        var narrow = p.build(0, 0, 0, 15, 5, 15);
        assertEquals(1, narrow.snapshot().objectCount());
        var wide = p.build(0, 0, 0, 15, 20, 15);
        assertEquals(2, wide.snapshot().objectCount(), "old valid entry kept + new slice scanned");
    }
}
