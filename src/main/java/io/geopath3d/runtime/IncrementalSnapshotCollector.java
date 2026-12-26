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
    private final Map<ChunkKey, Long> chunkVersions = new LinkedHashMap<>();
    private final Map<ChunkKey, Long> chunkLifecycles = new LinkedHashMap<>();
    private final Map<ChunkKey, Map<Long, Shape3D>> chunkShapes = new LinkedHashMap<>();
    private final Map<Long, io.geopath3d.environment.SurfaceProperties> surfaceByPos = new LinkedHashMap<>();
    private final int chunkMinX, chunkMinZ, chunkMaxX, chunkMaxZ;
    private final Object startWorldIdentity;

    private int cursorX, cursorY, cursorZ;
    private boolean complete;
    private long scannedBlocks, sliceCount, totalNanos;
    /** PHASE-19: non-null when the region changed during collection; such data must not be used. */
    private String inconsistency;
    private RegionVersion startVersion;
    private RegionVersion baselineVersion;
    private int restarts;
    private RegionVersion completedVersion;
    private SnapshotResult cachedBuild;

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
        this.startWorldIdentity = source.worldIdentity();
        for (int cx = chunkMinX; cx <= chunkMaxX; cx++)
            for (int cz = chunkMinZ; cz <= chunkMaxZ; cz++) {
                ChunkKey key = new ChunkKey(cx, cz);
                states.put(key, source.chunkState(cx * 16, cz * 16));
                chunkVersions.put(key, source.reliableChunkVersions() ? source.chunkVersion(cx * 16, cz * 16) : 0L);
                chunkLifecycles.put(key, source.reliableChunkVersions() ? source.chunkLifecycleVersion(cx * 16, cz * 16) : 0L);
            }
        this.startVersion = captureVersion();
        this.baselineVersion = this.startVersion;
    }

    public void cancel() { cancelled.set(true); cachedBuild = null; }
    public boolean isCancelled() { return cancelled.get(); }
    /** PHASE-36: a cancelled collection is never complete and can never be published. */
    public boolean isComplete() { return complete && !cancelled.get(); }
    /** PHASE-19: non-null when the collected data is mixed-timepoint and must not be planned. */
    public String inconsistency() { return inconsistency; }
    public boolean isConsistent() { return inconsistency == null && complete && !cancelled.get(); }
    public RegionVersion startVersion() { return startVersion; }
    public RegionVersion completedVersion() { return completedVersion; }
    public RegionVersion currentVersion() { return captureVersion(); }
    /** PHASE-20: baseline of the current scan pass (updated on every restart). */
    public RegionVersion currentBaselineVersion() { return baselineVersion; }

    private RegionVersion captureVersion() {
        return RegionVersion.capture(source, worldToken, dimension, minX, minZ, maxX, maxZ);
    }

    /** True if the live region still matches the version captured when this snapshot completed. */
    public boolean versionStillMatches() {
        if (completedVersion == null) return false;
        return completedVersion.matches(captureVersion());
    }
    public Object worldToken() { return worldToken; }
    public String dimension() { return dimension; }
    public int minX() { return minX; } public int minY() { return minY; } public int minZ() { return minZ; }
    public int maxX() { return maxX; } public int maxY() { return maxY; } public int maxZ() { return maxZ; }
    public long scannedBlocks() { return scannedBlocks; }
    public long sliceCount() { return sliceCount; }
    /** PHASE-20: number of times the scan restarted because the world version changed. */
    public int restartCount() { return restarts; }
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
            Long v = chunkVersions.get(e.getKey());
            h = mix(h, v == null ? 0L : v);
        }
        for (Map.Entry<ChunkKey, Map<Long, Shape3D>> e : chunkShapes.entrySet()) {
            for (Map.Entry<Long, Shape3D> se : e.getValue().entrySet()) {
                h = mix(h, se.getKey());
                h = mixShape(h, se.getValue());
            }
        }
        for (Map.Entry<Long, io.geopath3d.environment.SurfaceProperties> e : surfaceByPos.entrySet()) {
            h = mix(h, e.getKey());
            h = mix(h, e.getValue().hashCode());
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

    /**
     * Collects up to maxBlocksThisSlice positions. Returns true when the region is complete.
     *
     * PHASE-19 consistency: before every slice the region's world identity, dimension, chunk
     * states AND chunk versions are compared with the baseline captured when the current scan
     * pass began. Any difference invalidates the data collected so far: the scan restarts from
     * scratch (or the collector becomes inconsistent if the world/dimension changed, or if the
     * source cannot report versions at all). Data from two timepoints is never combined into one
     * snapshot. When the last slice completes, the version is checked again (V_before == V_after);
     * a mismatch restarts collection instead of completing.
     */
    public boolean collectSlice(int maxBlocksThisSlice) {
        long __t0 = PerfTrace.begin(); long __a0 = PerfTrace.allocNow(); long __c0 = PerfTrace.cpuNow();
        try { return collectSliceInternal(maxBlocksThisSlice); }
        finally { PerfTrace.record("collection_slice", __t0, __a0, __c0); }
    }

    private boolean collectSliceInternal(int maxBlocksThisSlice) {
        if (cancelled.get()) return false;
        if (inconsistency != null) return false;
        long t0 = System.nanoTime();

        // World identity and dimension must never change during a collection.
        Object nowWorld = source.worldIdentity();
        if (startWorldIdentity != null && nowWorld != null && !startWorldIdentity.equals(nowWorld)) {
            inconsistency = "world identity changed during collection";
            return false;
        }
        String nowDim = source.worldDimension();
        if (nowDim != null && !dimension.equals(nowDim)) {
            inconsistency = "dimension changed during collection";
            return false;
        }

        // Version check against the baseline of the current scan pass.
        RegionVersion current = captureVersion();
        if (!current.reliable()) {
            // We cannot prove the data is from one timepoint. Keep scanning is pointless for
            // planning; mark inconsistent so build()/submit refuse it.
            inconsistency = "chunk versions are not reliable; cannot prove consistent snapshot";
            return false;
        }
        if (baselineVersion == null || !baselineVersion.matches(current)) {
            // Region state/version changed: discard everything and restart from the current version.
            restart(current);
        }
        if (complete) {
            // A previous pass completed but the version changed; the restart above cleared it.
            complete = false;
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
            // PHASE-22: block surface material properties travel with the snapshot; the core
            // queries them per tick by position and never touches Minecraft block classes.
            io.geopath3d.environment.SurfaceProperties surface = source.surfacePropertiesAt(cursorX, cursorY, cursorZ);
            if (surface != null) surfaceByPos.put(pack(cursorX, cursorY, cursorZ), surface);
            scannedBlocks++;
            done++;
            cursorX++;
            if (cursorX > maxX) {
                cursorX = minX; cursorY++;
                if (cursorY > maxY) { cursorY = minY; cursorZ++; if (cursorZ > maxZ) { complete = true; break; } }
            }
        }

        if (complete) {
            // Full post-completion version check: V_before == V_after. If anything changed while
            // the last slice was reading, the data is mixed-timepoint: restart.
            RegionVersion after = captureVersion();
            if (!after.reliable()) {
                inconsistency = "chunk versions became unreliable during collection";
                return false;
            }
            if (!baselineVersion.matches(after)) {
                restart(after);
                complete = false;
            } else {
                completedVersion = after;
            }
        }
        sliceCount++;
        totalNanos += System.nanoTime() - t0;
        return complete;
    }

    private void restart(RegionVersion current) {
        restarts++;
        cachedBuild = null;
        chunkShapes.clear();
        surfaceByPos.clear();
        states.clear();
        chunkVersions.clear();
        for (RegionVersion.ChunkRecord r : current.chunks().values()) {
            states.put(r.key(), r.state());
            chunkVersions.put(r.key(), r.version());
        }
        cursorX = minX; cursorY = minY; cursorZ = minZ;
        complete = false;
        scannedBlocks = 0;
        completedVersion = null;
        baselineVersion = current;
    }

    /** Builds the immutable snapshot. Only valid when complete. */
    public SnapshotResult build() {
        if (cancelled.get()) throw new IllegalStateException("snapshot collection was cancelled");
        if (cachedBuild != null) return cachedBuild;
        long __t0 = PerfTrace.begin(); long __a0 = PerfTrace.allocNow(); long __c0 = PerfTrace.cpuNow();
        try {
            SnapshotResult r = buildInternal();
            cachedBuild = r;
            return r;
        } finally { PerfTrace.record("snapshot_build", __t0, __a0, __c0); }
    }

    private SnapshotResult buildInternal() {
        if (cancelled.get()) throw new IllegalStateException("snapshot collection was cancelled");
        if (!complete) throw new IllegalStateException("snapshot collection incomplete");
        if (inconsistency != null) throw new IllegalStateException("snapshot inconsistent: " + inconsistency);
        if (completedVersion == null) throw new IllegalStateException("snapshot version was never confirmed");
        if (!completedVersion.matches(baselineVersion))
            throw new IllegalStateException("snapshot version changed after completion");
        List<CollisionObject> objects = new ArrayList<>();
        long id = 1;
        for (Map.Entry<ChunkKey, Map<Long, Shape3D>> e : chunkShapes.entrySet())
            for (Shape3D s : e.getValue().values())
                objects.add(new CollisionObject(id++, s, Transform3D.IDENTITY));
        long revision = contentRevision();
        AABB bounds = AABB.of(minX, minY, minZ, maxX + 1, maxY + 1, maxZ + 1);
        EnvironmentSnapshot snapshot = new EnvironmentSnapshot(revision, objects, bounds,
                new io.geopath3d.environment.SurfacePropertyMap(surfaceByPos));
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
