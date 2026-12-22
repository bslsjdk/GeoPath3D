package io.geopath3d.runtime;

import io.geopath3d.geometry.AABB;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-17 explicit spatial coverage model for a snapshot build.
 *
 * It records, for the requested region:
 *  - which chunk columns are LOADED / UNLOADED / UPDATING (never just one enclosing AABB);
 *  - the requested region bounds and the Y range actually scanned;
 *  - which chunk columns are complete and usable for planning.
 *
 * {@link #covers(AABB)} is the path-level safety query: a box is covered only if its whole
 * volume lies inside the requested region, inside the scanned Y range, and over LOADED chunk
 * columns. An unknown chunk is never air.
 */
public final class ChunkCoverage {
    public enum State { LOADED, UNLOADED, UPDATING, OUTSIDE_REQUEST }

    private final int reqMinX, reqMaxX, reqMinZ, reqMaxZ;
    private final int scanMinY, scanMaxY; // inclusive block Y; empty when scanMinY > scanMaxY
    private final Map<ChunkKey, WorldStateSource.ChunkState> chunkStates;
    private final int loadedColumns;
    private final int unknownColumns;
    private final List<ChunkKey> unknownChunks;

    public ChunkCoverage(int reqMinX, int reqMaxX, int reqMinZ, int reqMaxZ,
                         int scanMinY, int scanMaxY,
                         Map<ChunkKey, WorldStateSource.ChunkState> chunkStates) {
        if (reqMinX > reqMaxX || reqMinZ > reqMaxZ)
            throw new IllegalArgumentException("invalid request bounds");
        if (chunkStates == null) throw new IllegalArgumentException("chunkStates required");
        this.reqMinX = reqMinX; this.reqMaxX = reqMaxX;
        this.reqMinZ = reqMinZ; this.reqMaxZ = reqMaxZ;
        this.scanMinY = scanMinY; this.scanMaxY = scanMaxY;
        this.chunkStates = Collections.unmodifiableMap(new LinkedHashMap<>(chunkStates));
        int loaded = 0, unknown = 0;
        List<ChunkKey> unknownList = new ArrayList<>();
        for (int x = reqMinX; x <= reqMaxX; x++) {
            for (int z = reqMinZ; z <= reqMaxZ; z++) {
                ChunkKey ck = ChunkKey.ofBlock(x, z);
                if (this.chunkStates.get(ck) == WorldStateSource.ChunkState.LOADED) loaded++;
                else unknown++;
            }
        }
        this.loadedColumns = loaded;
        this.unknownColumns = unknown;
        for (ChunkKey ck : this.chunkStates.keySet()) {
            if (this.chunkStates.get(ck) != WorldStateSource.ChunkState.LOADED) unknownList.add(ck);
        }
        this.unknownChunks = List.copyOf(unknownList);
    }

    public State stateAt(int blockX, int blockZ) {
        if (blockX < reqMinX || blockX > reqMaxX || blockZ < reqMinZ || blockZ > reqMaxZ)
            return State.OUTSIDE_REQUEST;
        WorldStateSource.ChunkState s = chunkStates.get(ChunkKey.ofBlock(blockX, blockZ));
        if (s == null) return State.OUTSIDE_REQUEST;
        return switch (s) {
            case LOADED -> State.LOADED;
            case UNLOADED -> State.UNLOADED;
            case UPDATING -> State.UPDATING;
        };
    }

    /** True only if the entire box is inside the requested region, the scanned Y range and loaded chunks. */
    public boolean covers(AABB box) {
        if (box == null) return false;
        if (!finite(box.minX()) || !finite(box.minY()) || !finite(box.minZ())
                || !finite(box.maxX()) || !finite(box.maxY()) || !finite(box.maxZ())) return false;
        if (scanMinY > scanMaxY) return false;
        if (box.minX() < reqMinX || box.maxX() > reqMaxX + 1.0) return false;
        if (box.minZ() < reqMinZ || box.maxZ() > reqMaxZ + 1.0) return false;
        if (box.minY() < scanMinY || box.maxY() > scanMaxY + 1.0) return false;
        int x0 = (int) Math.floor(box.minX());
        int x1 = (int) Math.ceil(box.maxX()) - 1;
        int z0 = (int) Math.floor(box.minZ());
        int z1 = (int) Math.ceil(box.maxZ()) - 1;
        for (int cx = x0 >> 4; cx <= x1 >> 4; cx++) {
            for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) {
                if (chunkStates.get(new ChunkKey(cx, cz)) != WorldStateSource.ChunkState.LOADED) return false;
            }
        }
        return true;
    }

    /** Swept volume from one box to another (a moving body). */
    public boolean coversSwept(AABB from, AABB to) {
        if (from == null || to == null) return false;
        return covers(from.union(to));
    }

    public int requestMinX() { return reqMinX; }
    public int requestMaxX() { return reqMaxX; }
    public int requestMinZ() { return reqMinZ; }
    public int requestMaxZ() { return reqMaxZ; }
    public int scanMinY() { return scanMinY; }
    public int scanMaxY() { return scanMaxY; }
    public int loadedColumns() { return loadedColumns; }
    public int unknownColumns() { return unknownColumns; }
    public boolean fullyLoaded() { return unknownColumns == 0; }
    public List<ChunkKey> unknownChunks() { return unknownChunks; }
    public Map<ChunkKey, WorldStateSource.ChunkState> chunkStates() { return chunkStates; }

    private static boolean finite(double d) { return Double.isFinite(d); }
}
