package io.geopath3d.environment;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * PHASE-22: immutable position-indexed surface properties collected with a snapshot. A position
 * not present in the map is UNKNOWN; an explicit UNKNOWN entry is also UNKNOWN. Missing data
 * never falls back to the start block's friction.
 */
public final class SurfacePropertyMap {
    private final Map<Long, SurfaceProperties> byPos;
    /** PHASE-35: allocation-free lookup for the per-tick motion query. */
    private final LongObjectMap<SurfaceProperties> byPosIndex;

    public SurfacePropertyMap(Map<Long, SurfaceProperties> byPos) {
        if (byPos == null) throw new IllegalArgumentException("map required");
        this.byPos = java.util.Collections.unmodifiableMap(new LinkedHashMap<>(byPos));
        this.byPosIndex = new LongObjectMap<>(byPos);
    }

    public static SurfacePropertyMap empty() { return new SurfacePropertyMap(Map.of()); }

    public SurfaceProperties at(long packedPos) {
        SurfaceProperties p = byPosIndex.get(packedPos);
        return p == null ? SurfaceProperties.UNKNOWN : p;
    }

    public int size() { return byPos.size(); }

    /** PHASE-22: all collected surface properties (for conservative parameter bounds). */
    public java.util.Collection<SurfaceProperties> values() { return byPos.values(); }

    public static long pack(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF);
    }
}
