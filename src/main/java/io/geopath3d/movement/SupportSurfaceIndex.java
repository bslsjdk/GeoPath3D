package io.geopath3d.movement;

import io.geopath3d.geometry.AABB;
import io.geopath3d.support.SupportSurface;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * PHASE-17: spatial index over support surfaces, built ONCE per environment snapshot and
 * published on that snapshot. Support queries look up only surfaces near the agent footprint
 * instead of re-deriving and linearly scanning every surface on every neighbor check.
 *
 * Correctness: query(region) returns a superset of all surfaces whose bounds intersect the
 * region (conservative, never misses). A surface is only filtered out by the index; the final
 * contact/area/normal decision is still made by {@link SupportSurface#contact}.
 */
public final class SupportSurfaceIndex {
    private final double cellSize;
    private final List<SupportSurface> surfaces;
    // PHASE-38: cells are keyed by the packed cell coordinate in a primitive long map, so a hot
    // support query neither allocates a CellKey nor boxes a Long per visited cell.
    private final LongMap<Set<Integer>> cells = new LongMap<>();
    private final Set<Integer> large = new LinkedHashSet<>();

    public record CellKey(int x, int y, int z) {}

    private static long pack(int x, int y, int z) {
        return ((long) x & 0x1FFFFF) << 42 | ((long) y & 0x1FFFFF) << 21 | ((long) z & 0x1FFFFF);
    }

    public SupportSurfaceIndex(List<SupportSurface> surfaces, double cellSize) {
        if (surfaces == null) throw new IllegalArgumentException("surfaces required");
        if (!(cellSize > 0) || !Double.isFinite(cellSize)) throw new IllegalArgumentException("cellSize must be > 0");
        this.surfaces = List.copyOf(surfaces);
        this.cellSize = cellSize;
        for (int i = 0; i < this.surfaces.size(); i++) insert(i, this.surfaces.get(i).bounds());
    }

    public static SupportSurfaceIndex build(List<SupportSurface> surfaces) {
        return new SupportSurfaceIndex(surfaces, 4.0);
    }

    private static int floorDiv(double v, double cell) { return (int) Math.floor(v / cell); }

    private void insert(int index, AABB b) {
        int x0 = floorDiv(b.minX(), cellSize), x1 = floorDiv(b.maxX(), cellSize);
        int y0 = floorDiv(b.minY(), cellSize), y1 = floorDiv(b.maxY(), cellSize);
        int z0 = floorDiv(b.minZ(), cellSize), z1 = floorDiv(b.maxZ(), cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 64) { large.add(index); return; }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            long k = pack(x, y, z);
            Set<Integer> set = cells.get(k);
            if (set == null) { set = new HashSet<>(); cells.put(k, set); }
            set.add(index);
        }
    }

    /**
     * PHASE-35: allocation-light any-match over the same conservative candidate superset as
     * {@link #query(AABB)}. The predicate may see the same surface more than once (multi-cell
     * bounds); returning true stops the scan immediately.
     */
    public boolean anyMatch(AABB region, java.util.function.Predicate<SupportSurface> test) {
        if (region == null) throw new IllegalArgumentException("region required");
        return anyMatch(region.minX(), region.minY(), region.minZ(),
                region.maxX(), region.maxY(), region.maxZ(), test);
    }

    /**
     * PHASE-38: primitive-coordinate variant of {@link #anyMatch(AABB, Predicate)} so the hot
     * support check does not allocate a query AABB. Same conservative candidate superset.
     */
    public boolean anyMatch(double minX, double minY, double minZ,
                            double maxX, double maxY, double maxZ,
                            java.util.function.Predicate<SupportSurface> test) {
        int x0 = floorDiv(minX, cellSize), x1 = floorDiv(maxX, cellSize);
        int y0 = floorDiv(minY, cellSize), y1 = floorDiv(maxY, cellSize);
        int z0 = floorDiv(minZ, cellSize), z1 = floorDiv(maxZ, cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 1_000_000) {
            for (int i = 0; i < surfaces.size(); i++) {
                AABB b = surfaces.get(i).bounds();
                if (b.minX() <= maxX && b.maxX() >= minX && b.minY() <= maxY && b.maxY() >= minY
                        && b.minZ() <= maxZ && b.maxZ() >= minZ && test.test(surfaces.get(i))) return true;
            }
            return false;
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            Set<Integer> set = cells.get(pack(x, y, z));
            if (set == null) continue;
            for (int i : set) if (test.test(surfaces.get(i))) return true;
        }
        for (int i : large) {
            AABB b = surfaces.get(i).bounds();
            if (b.minX() <= maxX && b.maxX() >= minX && b.minY() <= maxY && b.maxY() >= minY
                    && b.minZ() <= maxZ && b.maxZ() >= minZ && test.test(surfaces.get(i))) return true;
        }
        return false;
    }

    /** Superset of surfaces whose bounds intersect the region. */
    public List<SupportSurface> query(AABB region) {
        if (region == null) throw new IllegalArgumentException("region required");
        Set<Integer> ids = new LinkedHashSet<>();
        int x0 = floorDiv(region.minX(), cellSize), x1 = floorDiv(region.maxX(), cellSize);
        int y0 = floorDiv(region.minY(), cellSize), y1 = floorDiv(region.maxY(), cellSize);
        int z0 = floorDiv(region.minZ(), cellSize), z1 = floorDiv(region.maxZ(), cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 1_000_000) {
            for (int i = 0; i < surfaces.size(); i++) if (surfaces.get(i).bounds().intersects(region)) ids.add(i);
            return materialize(ids);
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            Set<Integer> set = cells.get(pack(x, y, z));
            if (set != null) ids.addAll(set);
        }
        for (int i : large) if (surfaces.get(i).bounds().intersects(region)) ids.add(i);
        return materialize(ids);
    }

    private List<SupportSurface> materialize(Set<Integer> ids) {
        List<SupportSurface> out = new ArrayList<>(ids.size());
        for (int i : ids) out.add(surfaces.get(i));
        return out;
    }

    public int size() { return surfaces.size(); }
    public int cellCount() { return cells.size(); }
    public int largeCount() { return large.size(); }
    public List<SupportSurface> all() { return surfaces; }

    /** PHASE-38: open-addressing long-keyed map for the grid cells (no key boxing on lookup). */
    private static final class LongMap<V> {
        private long[] keys = new long[16];
        private Object[] vals = new Object[16];
        private int mask = 15;
        private int size;

        @SuppressWarnings("unchecked")
        V get(long k) {
            int i = hash(k) & mask;
            while (true) {
                Object v = vals[i];
                if (v == null) return null;
                if (keys[i] == k) return (V) v;
                i = (i + 1) & mask;
            }
        }

        void put(long k, V v) {
            if ((size + 1) * 4 > vals.length * 3) rehash();
            int i = hash(k) & mask;
            while (true) {
                Object cur = vals[i];
                if (cur == null) {
                    keys[i] = k;
                    vals[i] = v;
                    size++;
                    return;
                }
                if (keys[i] == k) { vals[i] = v; return; }
                i = (i + 1) & mask;
            }
        }

        private void rehash() {
            long[] oldK = keys;
            Object[] oldV = vals;
            int cap = oldK.length * 2;
            keys = new long[cap];
            vals = new Object[cap];
            mask = cap - 1;
            size = 0;
            for (int i = 0; i < oldK.length; i++) {
                Object v = oldV[i];
                if (v != null) put(oldK[i], (V) v);
            }
        }

        private static int hash(long k) {
            long h = k * 0x9E3779B97F4A7C15L;
            h ^= (h >>> 32);
            return (int) h;
        }

        int size() { return size; }
    }
}
