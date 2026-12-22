package io.geopath3d.runtime;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.*;

/**
 * PHASE-17 world snapshot provider.
 *
 * Semantics:
 *  - Chunk LOADED + collision shape  -> obstacle object.
 *  - Chunk LOADED + empty shape      -> free (air-like).
 *  - Chunk UNLOADED / UPDATING       -> UNKNOWN, never air. The snapshot carries an explicit
 *    {@link ChunkCoverage}; the planning region is NOT reduced to one enclosing AABB. Unknown
 *    columns inside the region remain unknown and {@link ChunkCoverage#covers(AABB)} rejects any
 *    body whose swept volume touches them.
 *  - Incremental update: per-chunk cached shapes keyed by the chunk's scanned vertical range;
 *    cache invalidation uses per-chunk versions when the source provides them (reliableChunkVersions),
 *    otherwise falls back to conservative global-version invalidation (rescan all cached chunks).
 *    A changed block in one chunk does not rescan unrelated chunks.
 *  - Cache correctness: the cached range is tracked per chunk; a wider requested Y range extends
 *    the scan instead of silently reusing a narrower cache. Narrower requests filter the snapshot
 *    and report the actual scanned Y range in the coverage.
 *
 * Not thread-safe by itself: the game adapter calls it on the main thread or under its own lock.
 */
public final class MinecraftWorldSnapshotProvider {
    private final WorldStateSource source;
    private final Map<ChunkKey, ChunkEntry> chunkCache = new HashMap<>();
    private final Set<ChunkKey> dirtyChunks = new HashSet<>();
    private long lastGlobalVersion = Long.MIN_VALUE;
    private long revision = 0;
    private long lastContentHash = 0;
    private int buildCount = 0;
    private int chunkScans = 0;
    private int chunkRebuilds = 0;

    private static final class ChunkEntry {
        final Map<Long, Shape3D> shapes; // key -> shape, valid for [minY, maxY]
        final int minY, maxY;
        final long version;
        ChunkEntry(Map<Long, Shape3D> shapes, int minY, int maxY, long version) {
            this.shapes = shapes; this.minY = minY; this.maxY = maxY; this.version = version;
        }
    }

    public MinecraftWorldSnapshotProvider(WorldStateSource source) {
        if (source == null) throw new IllegalArgumentException("source required");
        this.source = source;
    }

    /**
     * Marks a chunk dirty after a block/state change; the next build rebuilds only that chunk.
     * The dirty marker is authoritative even if the source does not bump its chunk version:
     * a dirty chunk is rebuilt from scratch (stale shapes must not survive).
     */
    public void markDirty(int blockX, int blockZ) { dirtyChunks.add(ChunkKey.ofBlock(blockX, blockZ)); }

    /**
     * Marks all cached chunks dirty (chunk unload/reload, dimension change, world switch).
     * This MUST truly invalidate everything: dirty markers are set for every cached chunk, the
     * cache is dropped, and the remembered global version is reset so a new world with the same
     * version numbers cannot reuse old shapes. Call this when the world/dimension changes.
     */
    public void markAllDirty() {
        dirtyChunks.addAll(chunkCache.keySet());
        chunkCache.clear();
        lastGlobalVersion = Long.MIN_VALUE;
        lastContentHash = 0;
    }

    public int cachedChunkCount() { return chunkCache.size(); }
    public int buildCount() { return buildCount; }
    public int chunkScanCount() { return chunkScans; }
    public int chunkRebuildCount() { return chunkRebuilds; }
    public long revision() { return revision; }
    public void resetCounters() { buildCount = 0; chunkScans = 0; chunkRebuilds = 0; }

    /** Current load state of the chunk containing the block position (never treats unknown as air). */
    public WorldStateSource.ChunkState chunkStateAt(int blockX, int blockZ) {
        return source.chunkState(blockX, blockZ);
    }

    /** Builds a snapshot over an inclusive block region. */
    public Result build(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
        if (minX > maxX || minY > maxY || minZ > maxZ) throw new IllegalArgumentException("invalid region bounds");
        int y0 = Math.max(minY, source.minY()), y1 = Math.min(maxY, source.maxY());
        if (y0 > y1) throw new IllegalArgumentException("requested Y range outside world height");
        boolean reliable = source.reliableChunkVersions();
        long globalVersion = source.environmentVersion();
        boolean globalChanged = globalVersion != lastGlobalVersion;
        if (globalChanged) lastGlobalVersion = globalVersion;

        // collect distinct chunks touched by the region
        Set<ChunkKey> regionChunks = new LinkedHashSet<>();
        for (int cx = minX >> 4; cx <= maxX >> 4; cx++)
            for (int cz = minZ >> 4; cz <= maxZ >> 4; cz++) regionChunks.add(new ChunkKey(cx, cz));

        Map<ChunkKey, WorldStateSource.ChunkState> states = new LinkedHashMap<>();
        for (ChunkKey ck : regionChunks) {
            WorldStateSource.ChunkState state = source.chunkState(ck.x() * 16, ck.z() * 16);
            states.put(ck, state);
            ChunkEntry cached = chunkCache.get(ck);
            boolean need = cached == null
                    || dirtyChunks.contains(ck)
                    || (reliable
                        ? cached.version != source.chunkVersion(ck.x() * 16, ck.z() * 16)
                        : globalChanged)
                    || state != WorldStateSource.ChunkState.LOADED
                    || cached.minY > y0 || cached.maxY < y1;
            if (need) {
                // Consume the dirty flag AFTER capturing it: the old code removed the flag and then
                // tested it again, which kept stale shapes when the version did not change.
                boolean wasDirty = dirtyChunks.remove(ck);
                if (state == WorldStateSource.ChunkState.LOADED) {
                    long currentVersion = reliable ? source.chunkVersion(ck.x() * 16, ck.z() * 16) : 0L;
                    boolean contentChanged = cached == null || wasDirty
                            || (reliable ? cached.version != currentVersion : globalChanged);
                    int scanLo = cached == null ? y0 : Math.min(cached.minY, y0);
                    int scanHi = cached == null ? y1 : Math.max(cached.maxY, y1);
                    Map<Long, Shape3D> shapes = new HashMap<>();
                    if (!contentChanged && cached != null) {
                        // Content unchanged, only the requested Y range grew (or stayed the same):
                        // keep the valid old entries and scan only the newly added slices.
                        for (Map.Entry<Long, Shape3D> e : cached.shapes.entrySet()) {
                            int ey = unpackY(e.getKey());
                            if (ey >= scanLo && ey <= scanHi) shapes.put(e.getKey(), e.getValue());
                        }
                        if (y0 < cached.minY) scanChunkYRange(ck, y0, cached.minY - 1, shapes);
                        if (y1 > cached.maxY) scanChunkYRange(ck, cached.maxY + 1, y1, shapes);
                    } else {
                        // Full rebuild: never keep stale entries (removed blocks must disappear).
                        scanChunkInto(ck, scanLo, scanHi, shapes);
                    }
                    chunkCache.put(ck, new ChunkEntry(shapes, scanLo, scanHi, currentVersion));
                    chunkScans++;
                    if (cached != null) chunkRebuilds++;
                } else {
                    chunkCache.remove(ck);
                }
            }
        }
        buildCount++;

        // Build objects only for the requested Y range, and only over loaded columns.
        List<CollisionObject> objects = new ArrayList<>();
        long id = 1;
        for (int x = minX; x <= maxX; x++) {
            for (int z = minZ; z <= maxZ; z++) {
                ChunkKey ck = ChunkKey.ofBlock(x, z);
                if (states.get(ck) != WorldStateSource.ChunkState.LOADED) continue;
                ChunkEntry entry = chunkCache.get(ck);
                if (entry == null) continue;
                for (int y = y0; y <= y1; y++) {
                    Shape3D s = entry.shapes.get(pack(x, y, z));
                    if (s != null) objects.add(new CollisionObject(id++, s, Transform3D.IDENTITY));
                }
            }
        }
        ChunkCoverage coverage = new ChunkCoverage(minX, maxX, minZ, maxZ, y0, y1, states);
        long hash = contentHash(objects, coverage);
        if (hash != lastContentHash) { revision++; lastContentHash = hash; }
        AABB bounds = coverage.loadedColumns() == 0
                ? new AABB(new Vector3(minX, minY, minZ), new Vector3(minX, minY, minZ))
                : AABB.of(minX, y0, minZ, maxX + 1, y1 + 1, maxZ + 1);
        return new Result(new EnvironmentSnapshot(revision, objects, bounds),
                coverage, bounds, coverage.fullyLoaded());
    }

    private long contentHash(List<CollisionObject> objects, ChunkCoverage coverage) {
        long h = 1469598103934665603L;
        h = mix(h, coverage.requestMinX()); h = mix(h, coverage.requestMaxX());
        h = mix(h, coverage.requestMinZ()); h = mix(h, coverage.requestMaxZ());
        h = mix(h, coverage.scanMinY()); h = mix(h, coverage.scanMaxY());
        h = mix(h, coverage.loadedColumns()); h = mix(h, coverage.unknownColumns());
        for (Map.Entry<ChunkKey, WorldStateSource.ChunkState> e : coverage.chunkStates().entrySet()) {
            h = mix(h, e.getKey().x()); h = mix(h, e.getKey().z());
            h = mix(h, e.getValue().ordinal());
        }
        for (CollisionObject o : objects) {
            h = mixShape(h, o.shape(), o.transform());
        }
        return h;
    }

    private static long mix(long h, long v) { return (h ^ v) * 1099511628211L; }

    private static long mixShape(long h, Shape3D shape, Transform3D t) {
        h = mix(h, shape.getClass().getName().hashCode());
        if (shape instanceof BoxShape b) {
            AABB w = b.worldBounds(t);
            h = mix(h, Double.hashCode(w.minX())); h = mix(h, Double.hashCode(w.minY()));
            h = mix(h, Double.hashCode(w.minZ())); h = mix(h, Double.hashCode(w.maxX()));
            h = mix(h, Double.hashCode(w.maxY())); h = mix(h, Double.hashCode(w.maxZ()));
        } else if (shape instanceof CompoundShape c) {
            h = mix(h, c.size());
            for (Shape3D child : c.children()) h = mixShape(h, child, t);
        } else {
            // unknown shape: hash its local bounds (no reliable exact decomposition available)
            AABB b = shape.localBounds();
            h = mix(h, Double.hashCode(b.minX())); h = mix(h, Double.hashCode(b.minY()));
            h = mix(h, Double.hashCode(b.minZ())); h = mix(h, Double.hashCode(b.maxX()));
            h = mix(h, Double.hashCode(b.maxY())); h = mix(h, Double.hashCode(b.maxZ()));
        }
        return h;
    }

    private void scanChunkInto(ChunkKey ck, int y0, int y1, Map<Long, Shape3D> out) {
        scanChunkYRange(ck, y0, y1, out);
    }

    private void scanChunkYRange(ChunkKey ck, int y0, int y1, Map<Long, Shape3D> out) {
        if (y0 > y1) return;
        int baseX = ck.x() * 16, baseZ = ck.z() * 16;
        for (int x = baseX; x < baseX + 16; x++) {
            for (int z = baseZ; z < baseZ + 16; z++) {
                for (int y = y0; y <= y1; y++) {
                    Shape3D s = source.collisionShapeAt(x, y, z);
                    if (s != null) out.put(pack(x, y, z), s);
                }
            }
        }
    }

    private static long pack(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }
    private static int unpackY(long k) { return (int) ((k >> 26) & 0xFFF); }

    public record Result(EnvironmentSnapshot snapshot, ChunkCoverage coverage,
                         AABB loadedBounds, boolean fullyLoaded) {
        public int loadedColumns() { return coverage.loadedColumns(); }
        public int unknownColumns() { return coverage.unknownColumns(); }
    }
}
