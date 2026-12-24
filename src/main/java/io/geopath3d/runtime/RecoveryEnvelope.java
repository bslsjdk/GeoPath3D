package io.geopath3d.runtime;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.geometry.AABB;

import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * PHASE-24: safety envelope of the REMAINING part of a recovery trajectory.
 *
 * Covers:
 *  - the current player collision box;
 *  - the swept body volume of every remaining trajectory step;
 *  - the landing support region (under the landing position, including ground friction area);
 *  - the chunk columns that contain any of the above;
 *  - the world identity, dimension and RegionVersion token of those chunks at build time.
 *
 * The envelope shrinks dynamically as {@code fromIndex} advances along the trajectory, so a
 * world change near the (now left-behind) start no longer invalidates an airborne recovery that
 * has already moved past it.
 */
public final class RecoveryEnvelope {
    public final List<AABB> remainingVolumes;
    public final AABB bounds;
    public final AABB landingSupport;
    public final Set<ChunkKey> chunks;
    public final Set<ChunkKey> supportChunks;
    public final long version;
    public final long generation;
    public final RegionVersion token;
    public final long supportMinY;

    private RecoveryEnvelope(List<AABB> volumes, AABB bounds, AABB landingSupport,
                             Set<ChunkKey> chunks, Set<ChunkKey> supportChunks,
                             long version, long generation, RegionVersion token, long supportMinY) {
        this.remainingVolumes = List.copyOf(volumes);
        this.bounds = bounds;
        this.landingSupport = landingSupport;
        this.chunks = Set.copyOf(chunks);
        this.supportChunks = Set.copyOf(supportChunks);
        this.version = version;
        this.generation = generation;
        this.token = token;
        this.supportMinY = supportMinY;
    }

    public static RecoveryEnvelope of(List<ActionTrajectory.Sample> samples, int fromIndex,
                                      AABB bodyLocalBox, AABB currentSupport,
                                      long generation, WorldStateSource source,
                                      Object worldToken, String dimension, AABB fullSupportBox) {
        var env = of(samples, fromIndex, bodyLocalBox, currentSupport, generation);
        if (source == null) return env;
        RegionVersion token = RegionVersion.captureForChunks(source, worldToken, dimension, env.chunks);
        return env.withToken(token, token.environmentVersion());
    }

    /** Alternate support box computed by the caller (e.g. exact landing friction area). */
    public RecoveryEnvelope withLandingSupport(AABB supportBox, long version) {
        List<AABB> vols = remainingVolumes;
        AABB union = bounds;
        Set<ChunkKey> ch = new LinkedHashSet<>(chunks);
        Set<ChunkKey> sch = new LinkedHashSet<>(chunksOf(supportBox));
        ch.addAll(sch);
        return new RecoveryEnvelope(vols, union, supportBox, ch, sch, version, generation, token, (long) Math.floor(supportBox.minY()));
    }

    public static RecoveryEnvelope of(List<ActionTrajectory.Sample> samples, int fromIndex,
                                      AABB bodyLocalBox, AABB currentSupport,
                                      long generation) {
        List<AABB> vols = new ArrayList<>();
        int start = Math.max(0, Math.min(fromIndex, Math.max(0, samples.size() - 1)));
        for (int i = start; i < samples.size(); i++) {
            AABB b = bodyLocalBox.translate(samples.get(i).position());
            vols.add(b);
            if (i > start) vols.add(b.union(bodyLocalBox.translate(samples.get(i - 1).position())));
        }
        if (vols.isEmpty()) vols.add(bodyLocalBox);
        AABB union = vols.get(0);
        for (AABB v : vols) union = union.union(v);
        // landing support: lowest solid contact around the end of the remaining trajectory
        io.geopath3d.math.Vector3 endPos = samples.get(Math.max(start, samples.size() - 1)).position();
        AABB support = currentSupport != null ? currentSupport
                : AABB.of(endPos.x() - 0.8, endPos.y() - 1.2, endPos.z() - 0.8,
                        endPos.x() + 0.8, endPos.y() + 0.05, endPos.z() + 0.8);
        Set<ChunkKey> chunks = chunksOf(union);
        for (ChunkKey k : chunksOf(support)) chunks.add(k);
        Set<ChunkKey> supportChunks = new LinkedHashSet<>(chunksOf(support));
        long ver = tokenVersionOf(samples);
        return new RecoveryEnvelope(vols, union, support, chunks, supportChunks,
                ver, generation, null, (long) Math.floor(support.minY()));
    }

    private static long tokenVersionOf(List<ActionTrajectory.Sample> s) { return 0; }

    public RecoveryEnvelope withToken(RegionVersion token, long version) {
        return new RecoveryEnvelope(remainingVolumes, bounds, landingSupport, chunks, supportChunks,
                version, generation, token, supportMinY);
    }


    /** Chunks touched by an AABB (block coordinates). */
    public static Set<ChunkKey> chunksOf(AABB box) {
        Set<ChunkKey> set = new LinkedHashSet<>();
        if (box == null) return set;
        int x0 = (int) Math.floor(box.minX()), x1 = (int) Math.floor(box.maxX());
        int z0 = (int) Math.floor(box.minZ()), z1 = (int) Math.floor(box.maxZ());
        for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
            for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) set.add(new ChunkKey(cx, cz));
        return set;
    }

    /** True when a block change's affected region intersects any remaining trajectory or support volume. */
    public boolean relevantChange(WorldStateSource.BlockChange c) {
        if (c == null) return true;
        AABB cb = AABB.of(c.minX() - 0.05, c.minY() - 0.05, c.minZ() - 0.05,
                c.maxX() + 1.05, c.maxY() + 1.05, c.maxZ() + 1.05);
        for (AABB v : remainingVolumes) {
            if (v.intersects(cb)) return true;
        }
        return landingSupport != null && landingSupport.intersects(cb);
    }

    /** True when all current chunks and lifecycle tokens in the envelope are LOADED in live. */
    public boolean chunksLoaded(RegionVersion live) {
        if (live == null) return false;
        for (ChunkKey k : chunks) {
            var rec = live.chunks().get(k);
            if (rec == null || rec.state() != WorldStateSource.ChunkState.LOADED) return false;
        }
        return true;
    }

    public boolean matchesBaseline(RegionVersion live) {
        if (live == null || token == null) return false;
        for (ChunkKey k : chunks) {
            var a = token.chunks().get(k);
            var b = live.chunks().get(k);
            if (a == null || b == null) return false;
            if (a.state() != b.state() || a.version() != b.version() || a.lifecycle() != b.lifecycle())
                return false;
        }
        return live.worldToken() == null || token.worldToken() == null
                || live.worldToken().equals(token.worldToken());
    }
}
