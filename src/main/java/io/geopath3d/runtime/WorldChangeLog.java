package io.geopath3d.runtime;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-20: Minecraft-free version/change ledger behind a live world source.
 *
 * It owns the monotonic world version, per-chunk content and lifecycle versions, and a bounded
 * history of affected block regions. Every recorded change consumes exactly one world version
 * and is stamped with it, so a range (since, now] either contains the change exactly once or
 * the range is reported incomplete. Nothing is ever guessed: a gap, an evicted record, a future
 * version or a world reset all make the range incomplete.
 */
public final class WorldChangeLog {
    public record Entry(int x, int y, int z, int minX, int minY, int minZ,
                        int maxX, int maxY, int maxZ, long version, String kind) {
        public WorldStateSource.BlockChange toChange() {
            return new WorldStateSource.BlockChange(x, y, z, minX, minY, minZ,
                    maxX, maxY, maxZ, version, kind);
        }
    }

    private final int maxEntries;
    private final int minY, maxY;
    private final java.util.Map<Long, Long> chunkVersions = new java.util.HashMap<>();
    private final java.util.Map<Long, Long> chunkLifecycles = new java.util.HashMap<>();
    private final ArrayDeque<Entry> history = new ArrayDeque<>();
    private long nextChunkVersion = 1;
    private long nextLifecycleVersion = 1;
    private long worldVersion = 1;
    private boolean truncated;

    public WorldChangeLog(int maxEntries, int minY, int maxY) {
        if (maxEntries < 1) throw new IllegalArgumentException("maxEntries must be >= 1");
        this.maxEntries = maxEntries;
        this.minY = minY;
        this.maxY = maxY;
    }

    private static long ckey(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }

    public long worldVersion() { return worldVersion; }
    public long chunkVersion(int cx, int cz) { return chunkVersions.getOrDefault(ckey(cx, cz), 0L); }
    public long chunkLifecycleVersion(int cx, int cz) { return chunkLifecycles.getOrDefault(ckey(cx, cz), 0L); }
    public boolean historyTruncated() { return truncated; }
    public int historySize() { return history.size(); }

    private void append(Entry e) {
        history.addLast(e);
        while (history.size() > maxEntries) {
            history.removeFirst();
            truncated = true;
        }
    }

    /**
     * Records a block change at (x,y,z). {@code neighborhood} widens the affected region to the
     * block plus its six face neighbors (for neighbor-dependent collision shapes).
     */
    public long recordBlockChange(int x, int y, int z, boolean neighborhood) {
        ChunkInvalidationRules.AffectedRegion r =
                ChunkInvalidationRules.affectedRegion(x, y, z, neighborhood);
        long v = ++worldVersion;
        append(new Entry(x, y, z, r.minX(), r.minY(), r.minZ(), r.maxX(), r.maxY(), r.maxZ(),
                v, neighborhood ? "neighbor" : "block"));
        for (int[] c : ChunkInvalidationRules.affectedChunks(x, z, neighborhood))
            chunkVersions.put(ckey(c[0], c[1]), nextChunkVersion++);
        return v;
    }

    /**
     * Records a chunk-level change (load, unload, replacement, full chunk-data refresh). The
     * affected region is the whole chunk column; both content and lifecycle versions bump.
     */
    public long recordChunkChange(int cx, int cz, String kind) {
        long v = ++worldVersion;
        int minX = cx << 4, minZ = cz << 4;
        append(new Entry(minX, minY, minZ, minX, minY, minZ, minX + 15, maxY, minZ + 15, v, kind));
        long key = ckey(cx, cz);
        chunkVersions.put(key, nextChunkVersion++);
        chunkLifecycles.put(key, nextLifecycleVersion++);
        return v;
    }

    /** World reset (world switch): invalidates every version and clears history. */
    public void reset() {
        worldVersion++;
        chunkVersions.clear();
        chunkLifecycles.clear();
        history.clear();
        truncated = false;
    }

    /**
     * Change information for (sinceVersion, worldVersion]. Incomplete when the range cannot be
     * proven fully covered: future version, evicted history, gap, or unrecorded version advance.
     */
    public WorldStateSource.ChangeRange range(long sinceVersion) {
        long now = worldVersion;
        if (sinceVersion > now)
            return WorldStateSource.ChangeRange.incomplete(sinceVersion, now,
                    "requested version is newer than live world version");
        if (sinceVersion == now)
            return new WorldStateSource.ChangeRange(sinceVersion, now, List.of(), true, "");
        if (history.isEmpty())
            return WorldStateSource.ChangeRange.incomplete(sinceVersion, now,
                    "no change records for version range");
        Entry first = history.peekFirst();
        Entry newest = history.peekLast();
        if (newest.version() != now)
            return WorldStateSource.ChangeRange.incomplete(sinceVersion, now,
                    "unrecorded world version advance");
        if (truncated && first.version() > sinceVersion + 1)
            return WorldStateSource.ChangeRange.incomplete(sinceVersion, now,
                    "change history truncated at version " + first.version());
        if (first.version() > sinceVersion + 1)
            return WorldStateSource.ChangeRange.incomplete(sinceVersion, now,
                    "change history gap at version " + first.version());
        List<WorldStateSource.BlockChange> out = new ArrayList<>();
        for (Entry e : history) if (e.version() > sinceVersion) out.add(e.toChange());
        return new WorldStateSource.ChangeRange(sinceVersion, now, List.copyOf(out), true, "");
    }
}
