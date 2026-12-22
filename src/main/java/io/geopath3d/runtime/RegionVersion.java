package io.geopath3d.runtime;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;

/**
 * PHASE-19 immutable version token for a rectangular block region.
 *
 * It records, for every chunk column in the region:
 *  - the chunk load state (LOADED / UNLOADED / UPDATING);
 *  - the per-chunk version;
 * and the world identity and dimension. Two tokens match only when the world identity,
 * dimension, reliability flag and every chunk record match. A token captured with unreliable
 * chunk versions can never prove consistency and is rejected by the acceptance gate.
 *
 * This is deliberately NOT the snapshot content revision: the revision describes collected
 * content, while this token describes the live world's version state at a point in time.
 */
public final class RegionVersion {
    public record ChunkRecord(ChunkKey key, WorldStateSource.ChunkState state, long version, long lifecycle) {
        public ChunkRecord(ChunkKey key, WorldStateSource.ChunkState state, long version) {
            this(key, state, version, 0L);
        }
    }

    private final Object worldToken;
    private final String dimension;
    private final boolean reliable;
    private final Map<ChunkKey, ChunkRecord> chunks;
    private final long environmentVersion;

    private RegionVersion(Object worldToken, String dimension, boolean reliable,
                          Map<ChunkKey, ChunkRecord> chunks, long environmentVersion) {
        this.worldToken = worldToken;
        this.dimension = dimension;
        this.reliable = reliable;
        this.chunks = Collections.unmodifiableMap(new LinkedHashMap<>(chunks));
        this.environmentVersion = environmentVersion;
    }

    /** Captures a token for exactly the given chunk columns (e.g. the chunks a path touches). */
    public static RegionVersion captureForChunks(WorldStateSource source, Object worldToken,
                                                 String dimension, Iterable<ChunkKey> keys) {
        if (source == null || worldToken == null || dimension == null || keys == null)
            throw new IllegalArgumentException("source, worldToken, dimension and keys required");
        boolean reliable = source.reliableChunkVersions();
        Map<ChunkKey, ChunkRecord> chunks = new LinkedHashMap<>();
        for (ChunkKey key : keys) {
            WorldStateSource.ChunkState st = source.chunkState(key.x() * 16, key.z() * 16);
            long v = reliable ? source.chunkVersion(key.x() * 16, key.z() * 16) : 0L;
            long lc = reliable ? source.chunkLifecycleVersion(key.x() * 16, key.z() * 16) : 0L;
            chunks.put(key, new ChunkRecord(key, st, v, lc));
        }
        return new RegionVersion(worldToken, dimension, reliable, chunks, source.environmentVersion());
    }

    public static RegionVersion capture(WorldStateSource source, Object worldToken, String dimension,
                                        int minX, int minZ, int maxX, int maxZ) {
        if (source == null || worldToken == null || dimension == null)
            throw new IllegalArgumentException("source, worldToken and dimension required");
        boolean reliable = source.reliableChunkVersions();
        Map<ChunkKey, ChunkRecord> chunks = new LinkedHashMap<>();
        for (int cx = minX >> 4; cx <= maxX >> 4; cx++)
            for (int cz = minZ >> 4; cz <= maxZ >> 4; cz++) {
                ChunkKey key = new ChunkKey(cx, cz);
                WorldStateSource.ChunkState st = source.chunkState(cx * 16, cz * 16);
                long v = reliable ? source.chunkVersion(cx * 16, cz * 16) : 0L;
                long lc = reliable ? source.chunkLifecycleVersion(cx * 16, cz * 16) : 0L;
                chunks.put(key, new ChunkRecord(key, st, v, lc));
            }
        return new RegionVersion(worldToken, dimension, reliable, chunks, source.environmentVersion());
    }

    /** Returns a token restricted to the given chunk keys (missing keys are omitted). */
    public RegionVersion subset(Iterable<ChunkKey> keys) {
        Map<ChunkKey, ChunkRecord> sub = new LinkedHashMap<>();
        for (ChunkKey k : keys) {
            ChunkRecord r = chunks.get(k);
            if (r != null) sub.put(k, r);
        }
        return new RegionVersion(worldToken, dimension, reliable, sub, environmentVersion);
    }

    /**
     * Chunk columns touched by a path polyline expanded by margin (player half-width + safety).
     * Used to scope the planning gate and execution checks to what the path actually crosses.
     */
    public static java.util.Set<ChunkKey> pathChunkKeys(java.util.List<io.geopath3d.math.Vector3> waypoints,
                                                        double margin) {
        java.util.Set<ChunkKey> keys = new java.util.LinkedHashSet<>();
        if (waypoints == null) return keys;
        for (int i = 0; i + 1 < waypoints.size(); i++) {
            var a = waypoints.get(i);
            var b = waypoints.get(i + 1);
            int x0 = (int) Math.floor(Math.min(a.x(), b.x()) - margin);
            int x1 = (int) Math.floor(Math.max(a.x(), b.x()) + margin);
            int z0 = (int) Math.floor(Math.min(a.z(), b.z()) - margin);
            int z1 = (int) Math.floor(Math.max(a.z(), b.z()) + margin);
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) keys.add(new ChunkKey(cx, cz));
        }
        return keys;
    }

    public Object worldToken() { return worldToken; }
    public String dimension() { return dimension; }
    public boolean reliable() { return reliable; }
    public long environmentVersion() { return environmentVersion; }
    public Map<ChunkKey, ChunkRecord> chunks() { return chunks; }
    public int chunkCount() { return chunks.size(); }

    public WorldStateSource.ChunkState stateOf(int blockX, int blockZ) {
        ChunkRecord r = chunks.get(ChunkKey.ofBlock(blockX, blockZ));
        return r == null ? null : r.state();
    }

    /** True only when world, dimension, reliability and every chunk record are identical. */
    public boolean matches(RegionVersion other) {
        if (other == null) return false;
        if (!reliable || !other.reliable) return false;
        if (!Objects.equals(worldToken, other.worldToken)) return false;
        if (!Objects.equals(dimension, other.dimension)) return false;
        if (!chunks.keySet().equals(other.chunks.keySet())) return false;
        for (Map.Entry<ChunkKey, ChunkRecord> e : chunks.entrySet()) {
            ChunkRecord a = e.getValue();
            ChunkRecord b = other.chunks.get(e.getKey());
            if (a == null || b == null) return false;
            if (a.state() != b.state() || a.version() != b.version()
                    || a.lifecycle() != b.lifecycle()) return false;
        }
        return true;
    }

    @Override public boolean equals(Object o) {
        return o instanceof RegionVersion v && matches(v);
    }

    @Override public int hashCode() {
        int h = Objects.hashCode(worldToken);
        h = 31 * h + Objects.hashCode(dimension);
        for (ChunkRecord r : chunks.values()) {
            h = 31 * h + r.key().hashCode();
            h = 31 * h + r.state().ordinal();
            h = 31 * h + Long.hashCode(r.version());
            h = 31 * h + Long.hashCode(r.lifecycle());
        }
        return h;
    }

    @Override public String toString() {
        return "RegionVersion[world=" + worldToken + ",dim=" + dimension + ",reliable=" + reliable
                + ",chunks=" + chunks.size() + "]";
    }
}
