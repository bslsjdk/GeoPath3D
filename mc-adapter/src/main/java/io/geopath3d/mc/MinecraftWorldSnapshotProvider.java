package io.geopath3d.mc;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.*;

/**
 * PHASE-16 world snapshot provider.
 *
 * Semantics:
 *  - Chunk LOADED + collision shape  -> obstacle object.
 *  - Chunk LOADED + empty shape      -> free (air-like).
 *  - Chunk UNLOADED / UPDATING       -> UNKNOWN, never air. Snapshot bounds are clipped to the
 *    loaded columns so planning cannot leave loaded space; fullyLoaded() reports whether the
 *    whole requested region was loaded.
 *  - Incremental update: per-chunk cached shapes, rebuild only dirty chunks; the environment
 *    version and snapshot revision advance only when content actually changed.
 *
 * Not thread-safe by itself: the game adapter calls it on the main thread or under its own lock.
 */
public final class MinecraftWorldSnapshotProvider {
    private final WorldStateSource source;
    /** Chunk -> (block key -> shape) for loaded chunks, restricted to scanned y range. */
    private final Map<ChunkKey, Map<Long, Shape3D>> chunkCache = new HashMap<>();
    private final Map<ChunkKey, WorldStateSource.ChunkState> chunkStateCache = new HashMap<>();
    private final Set<ChunkKey> dirtyChunks = new HashSet<>();
    private long lastVersion = Long.MIN_VALUE;
    private long revision = 0;
    private long lastContentHash = 0;
    private int buildCount = 0;
    private int chunkScans = 0;
    private int chunkRebuilds = 0;

    public MinecraftWorldSnapshotProvider(WorldStateSource source) {
        if (source == null) throw new IllegalArgumentException("source required");
        this.source = source;
    }

    /** Marks a chunk dirty after a block/state change; the next build rebuilds only that chunk. */
    public void markDirty(int blockX, int blockZ) { dirtyChunks.add(ChunkKey.ofBlock(blockX, blockZ)); }

    /** Marks all cached chunks dirty (chunk unload/reload, dimension change). */
    public void markAllDirty() { dirtyChunks.addAll(chunkCache.keySet()); }

    public int cachedChunkCount() { return chunkCache.size(); }
    public int buildCount() { return buildCount; }
    public int chunkScanCount() { return chunkScans; }
    public int chunkRebuildCount() { return chunkRebuilds; }
    public long revision() { return revision; }

    /** Current load state of the chunk containing the block position (never treats unknown as air). */
    public WorldStateSource.ChunkState chunkStateAt(int blockX, int blockZ) {
        return source.chunkState(blockX, blockZ);
    }

    /** Builds a snapshot over an inclusive block region. */
    public Result build(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
        if (minX > maxX || minY > maxY || minZ > maxZ) throw new IllegalArgumentException("invalid region bounds");
        int y0 = Math.max(minY, source.minY()), y1 = Math.min(maxY, source.maxY());
        long version = source.environmentVersion();
        boolean versionChanged = version != lastVersion;
        if (versionChanged) lastVersion = version;

        // collect the distinct chunks touched by the region
        Set<ChunkKey> regionChunks = new LinkedHashSet<>();
        for (int cx = minX >> 4; cx <= maxX >> 4; cx++)
            for (int cz = minZ >> 4; cz <= maxZ >> 4; cz++) regionChunks.add(new ChunkKey(cx, cz));

        for (ChunkKey ck : regionChunks) {
            WorldStateSource.ChunkState state = source.chunkState(ck.x() * 16, ck.z() * 16);
            WorldStateSource.ChunkState prev = chunkStateCache.get(ck);
            boolean known = chunkCache.containsKey(ck) && prev == state;
            boolean need = !known || dirtyChunks.contains(ck) || versionChanged;
            if (need) {
                if (state == WorldStateSource.ChunkState.LOADED) {
                    chunkCache.put(ck, scanChunk(ck, y0, y1));
                    if (known || chunkScans > 0) chunkRebuilds++;
                    chunkScans++;
                } else {
                    chunkCache.remove(ck);
                }
                chunkStateCache.put(ck, state);
                dirtyChunks.remove(ck);
            }
        }
        buildCount++;

        List<CollisionObject> objects = new ArrayList<>();
        long id = 1;
        int loadedColumns = 0, unknownColumns = 0;
        int lx0 = Integer.MAX_VALUE, lx1 = Integer.MIN_VALUE, lz0 = Integer.MAX_VALUE, lz1 = Integer.MIN_VALUE;
        for (int x = minX; x <= maxX; x++) {
            for (int z = minZ; z <= maxZ; z++) {
                ChunkKey ck = ChunkKey.ofBlock(x, z);
                if (chunkStateCache.get(ck) != WorldStateSource.ChunkState.LOADED) { unknownColumns++; continue; }
                loadedColumns++;
                lx0 = Math.min(lx0, x); lx1 = Math.max(lx1, x);
                lz0 = Math.min(lz0, z); lz1 = Math.max(lz1, z);
                Map<Long, Shape3D> shapes = chunkCache.get(ck);
                for (int y = y0; y <= y1; y++) {
                    Shape3D s = shapes.get(pack(x, y, z));
                    if (s != null) objects.add(new CollisionObject(id++, s, Transform3D.IDENTITY));
                }
            }
        }
        long hash = contentHash(objects, loadedColumns, lx0, lx1, lz0, lz1);
        if (hash != lastContentHash) { revision++; lastContentHash = hash; }
        AABB bounds = loadedColumns == 0
                ? new AABB(new Vector3(minX, minY, minZ), new Vector3(minX, minY, minZ))
                : AABB.of(lx0, y0, lz0, lx1 + 1, y1 + 1, lz1 + 1);
        return new Result(new EnvironmentSnapshot(revision, objects, bounds),
                loadedColumns, unknownColumns, bounds, unknownColumns == 0);
    }

    private long contentHash(List<CollisionObject> objects, int loadedColumns,
                             int lx0, int lx1, int lz0, int lz1) {
        long h = 1469598103934665603L;
        h = (h ^ loadedColumns) * 1099511628211L;
        h = (h ^ (lx0 * 31 + lx1 * 131 + lz0 * 8191 + lz1 * 131071)) * 1099511628211L;
        for (CollisionObject o : objects) {
            AABB b = o.worldBounds();
            long bh = Double.hashCode(b.minX()) ^ (Double.hashCode(b.maxY()) * 31L)
                    ^ (Double.hashCode(b.minZ()) * 131L) ^ (Double.hashCode(b.sizeY()) * 8191L);
            h = (h ^ bh) * 1099511628211L;
        }
        return h;
    }

    private Map<Long, Shape3D> scanChunk(ChunkKey ck, int y0, int y1) {
        Map<Long, Shape3D> out = new HashMap<>();
        int baseX = ck.x() * 16, baseZ = ck.z() * 16;
        for (int x = baseX; x < baseX + 16; x++) {
            for (int z = baseZ; z < baseZ + 16; z++) {
                for (int y = y0; y <= y1; y++) {
                    Shape3D s = source.collisionShapeAt(x, y, z);
                    if (s != null) out.put(pack(x, y, z), s);
                }
            }
        }
        return out;
    }

    private static long pack(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }

    public record Result(EnvironmentSnapshot snapshot, int loadedColumns, int unknownColumns,
                         AABB loadedBounds, boolean fullyLoaded) {}
}
