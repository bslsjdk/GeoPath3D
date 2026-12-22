package io.geopath3d.runtime;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * PHASE-18: incremental, cancellable snapshot collection over a {@link WorldStateSource}.
 *
 * This class is Minecraft-free: the Fabric adapter supplies a source that reads the live
 * ClientWorld on the client thread. The collector scans a bounded number of block positions per
 * {@link #collectSlice(int)} call, so a large region (e.g. 81 chunks x 384 y) is spread across
 * many client ticks instead of blocking one tick.
 *
 * Safety rules:
 *  - Unknown (UNLOADED/UPDATING) chunks are skipped and never read; they stay unknown in coverage.
 *  - An incomplete collection is never handed to the planner ({@link #isComplete()}).
 *  - World identity, dimension, region and a content revision are recorded; the caller must
 *    re-check them before accepting a result.
 *  - Cancellation stops further work immediately.
 */
public final class IncrementalSnapshotCollector {
    private final WorldStateSource source;
    private final Object worldToken;
    private final String dimension;
    private final int minX, minY, minZ, maxX, maxY, maxZ;
    private final int blocksPerSlice;
    private final AtomicBoolean cancelled = new AtomicBoolean(false);
    private final Map<ChunkKey, WorldStateSource.ChunkState> states = new LinkedHashMap<>();
    private final Map<ChunkKey, Map<Long, Shape3D>> chunkShapes = new LinkedHashMap<>();
    private final int chunkMinX, chunkMinZ, chunkMaxX, chunkMaxZ;

    private int cursorX, cursorY, cursorZ;
    private boolean complete;
    private long scannedBlocks, sliceCount, totalNanos;

    public IncrementalSnapshotCollector(WorldStateSource source, Object worldToken, String dimension,
                                        int minX, int minY, int minZ, int maxX, int maxY, int maxZ,
                                        int blocksPerSlice) {
        if (source == null || worldToken == null || dimension == null)
            throw new IllegalArgumentException("source, worldToken and dimension required");
        if (minX > maxX || minY > maxY || minZ > maxZ) throw new IllegalArgumentException("invalid region");
        if (blocksPerSlice < 1) throw new IllegalArgumentException("blocksPerSlice must be >= 1");
        this.source = source;
        this.worldToken = worldToken;
        this.dimension = dimension;
        this.minX = minX; this.minY = minY; this.minZ = minZ;
        this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
        this.blocksPerSlice = blocksPerSlice;
        this.chunkMinX = minX >> 4; this.chunkMinZ = minZ >> 4;
        this.chunkMaxX = maxX >> 4; this.chunkMaxZ = maxZ >> 4;
        this.cursorX = minX; this.cursorY = minY; this.cursorZ = minZ;
        for (int cx = chunkMinX; cx <= chunkMaxX; cx++)
            for (int cz = chunkMinZ; cz <= chunkMaxZ; cz++)
                states.put(new ChunkKey(cx, cz), source.chunkState(cx * 16, cz * 16));
    }

    public void cancel() { cancelled.set(true); }
    public boolean isCancelled() { return cancelled.get(); }
    public boolean isComplete() { return complete; }
    public Object worldToken() { return worldToken; }
    public String dimension() { return dimension; }
    public int minX() { return minX; } public int minY() { return minY; } public int minZ() { return minZ; }
    public int maxX() { return maxX; } public int maxY() { return maxY; } public int maxZ() { return maxZ; }
    public long scannedBlocks() { return scannedBlocks; }
    public long sliceCount() { return sliceCount; }
    public long totalNanos() { return totalNanos; }
    public long contentRevision() {
        long h = 1469598103934665603L;
        h = mix(h, System.identityHashCode(worldToken));
        h = mix(h, dimension.hashCode());
        h = mix(h, minX); h = mix(h, minY); h = mix(h, minZ);
        h = mix(h, maxX); h = mix(h, maxY); h = mix(h, maxZ);
        for (Map.Entry<ChunkKey, WorldStateSource.ChunkState> e : states.entrySet()) {
            h = mix(h, e.getKey().x()); h = mix(h, e.getKey().z());
            h = mix(h, e.getValue().ordinal());
        }
        for (Map.Entry<ChunkKey, Map<Long, Shape3D>> e : chunkShapes.entrySet()) {
            for (Map.Entry<Long, Shape3D> se : e.getValue().entrySet()) {
                h = mix(h, se.getKey());
                h = mixShape(h, se.getValue());
            }
        }
        return h;
    }
    private static long mix(long h, long v) { return (h ^ v) * 1099511628211L; }
    private static long mixShape(long h, Shape3D shape) {
        if (shape instanceof CompoundShape c) {
            h = mix(h, c.size());
            for (Shape3D ch : c.children()) h = mixShape(h, ch);
            return h;
        }
        AABB b = shape.localBounds();
        h = mix(h, Double.hashCode(b.minX())); h = mix(h, Double.hashCode(b.minY()));
        h = mix(h, Double.hashCode(b.minZ())); h = mix(h, Double.hashCode(b.maxX()));
        h = mix(h, Double.hashCode(b.maxY())); h = mix(h, Double.hashCode(b.maxZ()));
        return h;
    }

    /** Collects up to maxBlocksThisSlice positions. Returns true when the region is complete. */
    public boolean collectSlice(int maxBlocksThisSlice) {
        if (complete || cancelled.get()) return complete;
        long t0 = System.nanoTime();
        // Re-check chunk load states at every slice. If any chunk changed (loaded/unloaded/
        // updating) the previously collected data for the region is no longer trustworthy:
        // restart collection from scratch. This keeps the "unknown is never air" invariant even
        // when a chunk unloads or loads mid-collection.
        boolean stateChanged = false;
        for (ChunkKey ck : new ArrayList<>(states.keySet())) {
            WorldStateSource.ChunkState now = source.chunkState(ck.x() * 16, ck.z() * 16);
            if (now != states.get(ck)) { states.put(ck, now); stateChanged = true; }
        }
        if (stateChanged) {
            chunkShapes.clear();
            cursorX = minX; cursorY = minY; cursorZ = minZ;
            complete = false;
            scannedBlocks = 0;
        }
        int budget = Math.max(1, Math.min(maxBlocksThisSlice, blocksPerSlice));
        int done = 0;
        while (done < budget && !complete) {
            if (cursorX > maxX) { cursorX = minX; cursorY++; if (cursorY > maxY) { cursorY = minY; cursorZ++; } continue; }
            if (cursorZ > maxZ) { complete = true; break; }
            int cx = cursorX >> 4, cz = cursorZ >> 4;
            WorldStateSource.ChunkState st = states.get(new ChunkKey(cx, cz));
            if (st != WorldStateSource.ChunkState.LOADED) {
                cursorX = (cx + 1) << 4;
                if (cursorX > maxX) { cursorX = minX; cursorY++; if (cursorY > maxY) { cursorY = minY; cursorZ++; } }
                continue;
            }
            Shape3D shape = source.collisionShapeAt(cursorX, cursorY, cursorZ);
            if (shape != null) {
                chunkShapes.computeIfAbsent(new ChunkKey(cx, cz), k -> new LinkedHashMap<>())
                        .put(pack(cursorX, cursorY, cursorZ), shape);
            }
            scannedBlocks++;
            done++;
            cursorX++;
            if (cursorX > maxX) {
                cursorX = minX; cursorY++;
                if (cursorY > maxY) { cursorY = minY; cursorZ++; if (cursorZ > maxZ) { complete = true; break; } }
            }
        }
        sliceCount++;
        totalNanos += System.nanoTime() - t0;
        return complete;
    }

    /** Builds the immutable snapshot. Only valid when complete. */
    public SnapshotResult build() {
        if (!complete) throw new IllegalStateException("snapshot collection incomplete");
        List<CollisionObject> objects = new ArrayList<>();
        long id = 1;
        for (Map.Entry<ChunkKey, Map<Long, Shape3D>> e : chunkShapes.entrySet())
            for (Shape3D s : e.getValue().values())
                objects.add(new CollisionObject(id++, s, Transform3D.IDENTITY));
        long revision = contentRevision();
        AABB bounds = AABB.of(minX, minY, minZ, maxX + 1, maxY + 1, maxZ + 1);
        EnvironmentSnapshot snapshot = new EnvironmentSnapshot(revision, objects, bounds);
        ChunkCoverage coverage = new ChunkCoverage(minX, maxX, minZ, maxZ, minY, maxY, states);
        return new SnapshotResult(new MinecraftWorldSnapshotProvider.Result(snapshot, coverage, bounds, coverage.fullyLoaded()));
    }

    public record SnapshotResult(MinecraftWorldSnapshotProvider.Result result) {
        public EnvironmentSnapshot snapshot() { return result.snapshot(); }
        public ChunkCoverage coverage() { return result.coverage(); }
        public long revision() { return result.snapshot().revision(); }
    }

    private static long pack(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }
}
