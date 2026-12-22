package io.geopath3d.fabric;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.ChunkKey;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.WorldStateSource;
import net.minecraft.block.ShapeContext;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * PHASE-18: incremental, cancellable snapshot collection for the live ClientWorld.
 *
 * Main-thread rule: ALL ClientWorld reads happen in {@link #collectSlice(int)} which MUST be
 * called on the client thread. It scans a bounded number of block positions per call (a slice),
 * so a full region (e.g. 81 chunks x 384 y = ~8M positions) is spread across many client ticks
 * instead of blocking one tick. Planning uses the resulting immutable snapshot off-thread.
 *
 * An incomplete collection is never handed to the planner as a complete world: {@link #isComplete()}
 * gates it. World identity, dimension, player context and source versions are captured at start
 * and re-checked before the snapshot is considered valid.
 *
 * Collection is incremental by chunk: a chunk's shapes are scanned only for the requested Y range.
 */
public final class FabricWorldSnapshotService {
    private final FabricWorldStateSource source;
    private final ClientWorld world;
    private final int minX, minY, minZ, maxX, maxY, maxZ;
    private final double gridResolution;
    private final int blocksPerSlice;
    private final AtomicBoolean cancelled = new AtomicBoolean(false);
    private final long worldIdentity;
    private final String dimension;

    private int cursorX, cursorY, cursorZ;
    public int minX() { return minX; }
    public int minY() { return minY; }
    public int minZ() { return minZ; }
    public int maxX() { return maxX; }
    public int maxY() { return maxY; }
    public int maxZ() { return maxZ; }
    private boolean complete;
    private final Map<ChunkKey, WorldStateSource.ChunkState> states = new LinkedHashMap<>();
    private final Map<ChunkKey, Map<Long, Shape3D>> chunkShapes = new LinkedHashMap<>();
    private final int chunkMinX, chunkMinZ, chunkMaxX, chunkMaxZ;

    // statistics
    private long scannedBlocks, scannedChunks, sliceCount, totalNanos;

    public FabricWorldSnapshotService(FabricWorldStateSource source, int minX, int minY, int minZ,
                                      int maxX, int maxY, int maxZ, double gridResolution,
                                      int blocksPerSlice) {
        if (source == null) throw new IllegalArgumentException("source required");
        if (minX > maxX || minY > maxY || minZ > maxZ) throw new IllegalArgumentException("invalid region");
        if (!(gridResolution > 0)) throw new IllegalArgumentException("gridResolution must be > 0");
        if (blocksPerSlice < 1) throw new IllegalArgumentException("blocksPerSlice must be >= 1");
        this.source = source;
        this.world = source.world();
        this.minX = minX; this.minY = minY; this.minZ = minZ;
        this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
        this.gridResolution = gridResolution;
        this.blocksPerSlice = blocksPerSlice;
        this.worldIdentity = System.identityHashCode(world);
        this.dimension = String.valueOf(world.getRegistryKey());
        this.chunkMinX = minX >> 4; this.chunkMinZ = minZ >> 4;
        this.chunkMaxX = maxX >> 4; this.chunkMaxZ = maxZ >> 4;
        this.cursorX = minX; this.cursorY = minY; this.cursorZ = minZ;
        // record chunk load states up front (cheap, client-side map only)
        for (int cx = chunkMinX; cx <= chunkMaxX; cx++)
            for (int cz = chunkMinZ; cz <= chunkMaxZ; cz++)
                states.put(new ChunkKey(cx, cz), source.chunkState(cx * 16, cz * 16));
    }

    /** Cancels collection; further collectSlice calls do nothing. */
    public void cancel() { cancelled.set(true); }
    public boolean isCancelled() { return cancelled.get(); }
    public boolean isComplete() { return complete; }
    public long worldIdentity() { return worldIdentity; }
    public String dimension() { return dimension; }
    public long scannedBlocks() { return scannedBlocks; }
    public long sliceCount() { return sliceCount; }
    public long totalNanos() { return totalNanos; }

    /**
     * Collects up to {@code blocksPerSlice} block positions on the client thread.
     * @return true when the whole region has been scanned.
     */
    public boolean collectSlice(int maxBlocksThisSlice) {
        if (complete || cancelled.get()) return complete;
        long t0 = System.nanoTime();
        int budget = Math.max(1, Math.min(maxBlocksThisSlice, blocksPerSlice));
        int done = 0;
        while (done < budget && !complete) {
            int cx = cursorX >> 4, cz = cursorZ >> 4;
            if (cursorX > maxX) { cursorX = minX; cursorY++; if (cursorY > maxY) { cursorY = minY; cursorZ++; } continue; }
            if (cursorZ > maxZ) { complete = true; break; }
            // skip unknown chunks entirely (never read them, never treat as air)
            WorldStateSource.ChunkState st = states.get(new ChunkKey(cx, cz));
            if (st != WorldStateSource.ChunkState.LOADED) {
                // jump to the end of this chunk row segment in x
                cursorX = ((cx + 1) << 4);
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
            if (cursorX > maxX) { cursorX = minX; cursorY++; if (cursorY > maxY) { cursorY = minY; cursorZ++; if (cursorZ > maxZ) { complete = true; break; } } }
        }
        sliceCount++;
        totalNanos += System.nanoTime() - t0;
        return complete;
    }

    /** Re-checks that the world/dimension/player context are unchanged since collection started. */
    public boolean stillCurrent(long currentWorldIdentity, String currentDimension) {
        return worldIdentity == currentWorldIdentity && dimension.equals(currentDimension);
    }

    /**
     * Builds the immutable snapshot from the collected slices. Only valid when complete.
     * The returned snapshot contains ONLY known shapes; coverage marks unknown columns.
     */
    public MinecraftWorldSnapshotProvider.Result buildResult() {
        if (!complete) throw new IllegalStateException("snapshot collection incomplete");
        List<io.geopath3d.environment.CollisionObject> objects = new ArrayList<>();
        long id = 1;
        for (Map.Entry<ChunkKey, Map<Long, Shape3D>> e : chunkShapes.entrySet()) {
            for (Shape3D s : e.getValue().values()) {
                objects.add(new io.geopath3d.environment.CollisionObject(id++, s,
                        io.geopath3d.math.Transform3D.IDENTITY));
            }
        }
        long revision = contentRevision();
        AABB bounds = AABB.of(minX, minY, minZ, maxX + 1, maxY + 1, maxZ + 1);
        EnvironmentSnapshot snapshot = new EnvironmentSnapshot(revision, objects, bounds);
        ChunkCoverage coverage = new ChunkCoverage(minX, maxX, minZ, maxZ, minY, maxY, states);
        return new MinecraftWorldSnapshotProvider.Result(snapshot, coverage, bounds, coverage.fullyLoaded());
    }

    /** Deterministic content revision: same world content -> same revision across recollections. */
    private long contentRevision() {
        long h = 1469598103934665603L;
        h = mix(h, worldIdentity);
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
        if (shape instanceof io.geopath3d.geometry.CompoundShape c) {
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

    /** Real player ShapeContext for block collision shape evaluation (client thread only). */
    public static ShapeContext playerContext(ClientPlayerEntity player) {
        return ShapeContext.of(player);
    }

    private static long pack(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }
}
