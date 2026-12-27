package io.geopath3d.spatial;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;

import java.util.*;

/**
 * Uniform 3D grid index with a large-object overflow list. Cell coordinates use mathematical
 * floor (correct for negative coordinates). A query checks every cell overlapped by the region
 * plus the large-object list, so it is conservative: it may return extra candidates, never fewer.
 */
public final class UniformGridSpatialIndex implements SpatialIndex {
    private final double cellSize;
    private final int maxCellsPerObject;
    // PHASE-38: cells are keyed by the packed cell coordinate in a primitive long map, so a
    // query neither allocates a CellKey nor boxes a Long per visited cell.
    private final LongMap<ArrayList<Long>> cells = new LongMap<>();
    private final Map<Long, AABB> entries = new LinkedHashMap<>();
    private final Map<Long, List<Long>> objectCells = new HashMap<>();
    private final List<Long> largeObjects = new ArrayList<>();

    public UniformGridSpatialIndex(double cellSize) { this(cellSize, 64); }

    public UniformGridSpatialIndex(double cellSize, int maxCellsPerObject) {
        if (!(cellSize > 0) || !Double.isFinite(cellSize)) throw new IllegalArgumentException("cellSize must be > 0");
        if (maxCellsPerObject < 1) throw new IllegalArgumentException("maxCellsPerObject must be >= 1");
        this.cellSize = cellSize;
        this.maxCellsPerObject = maxCellsPerObject;
    }

    public static long pack(int x, int y, int z) {
        return ((long) x & 0x1FFFFF) << 42 | ((long) y & 0x1FFFFF) << 21 | ((long) z & 0x1FFFFF);
    }

    public static int unpackX(long k) { return (int) (k >> 42) << 11 >> 11; }
    public static int unpackY(long k) { return (int) (k >> 21) << 11 >> 11; }
    public static int unpackZ(long k) { return (int) k << 11 >> 11; }

    private static int floorDiv(double v, double cell) { return (int) Math.floor(v / cell); }

    public record CellKey(int x, int y, int z) {}

    private static CellKey cellOf(Vector3 p, double cell) {
        return new CellKey(floorDiv(p.x(), cell), floorDiv(p.y(), cell), floorDiv(p.z(), cell));
    }

    @Override public void insert(long id, AABB bounds) {
        if (bounds == null) throw new IllegalArgumentException("bounds required");
        if (entries.containsKey(id)) remove(id);
        entries.put(id, bounds);
        int x0 = floorDiv(bounds.minX(), cellSize), x1 = floorDiv(bounds.maxX(), cellSize);
        int y0 = floorDiv(bounds.minY(), cellSize), y1 = floorDiv(bounds.maxY(), cellSize);
        int z0 = floorDiv(bounds.minZ(), cellSize), z1 = floorDiv(bounds.maxZ(), cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > maxCellsPerObject) {
            largeObjects.add(Long.valueOf(id));
            return;
        }
        List<Long> keys = new ArrayList<>((int) count);
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            long k = pack(x, y, z);
            keys.add(k);
            ArrayList<Long> list = cells.get(k);
            if (list == null) { list = new ArrayList<>(4); cells.put(k, list); }
            list.add(Long.valueOf(id));
        }
        objectCells.put(id, keys);
    }

    @Override public void remove(long id) {
        if (!entries.containsKey(id)) return;
        entries.remove(id);
        largeObjects.remove(Long.valueOf(id));
        List<Long> keys = objectCells.remove(id);
        if (keys != null) {
            Long boxed = Long.valueOf(id);
            for (long k : keys) {
                ArrayList<Long> list = cells.get(k);
                if (list != null) {
                    list.remove(boxed);
                    if (list.isEmpty()) cells.remove(k);
                }
            }
        }
    }

    @Override public List<Long> query(AABB region) {
        Set<Long> out = new LinkedHashSet<>();
        int x0 = floorDiv(region.minX(), cellSize), x1 = floorDiv(region.maxX(), cellSize);
        int y0 = floorDiv(region.minY(), cellSize), y1 = floorDiv(region.maxY(), cellSize);
        int z0 = floorDiv(region.minZ(), cellSize), z1 = floorDiv(region.maxZ(), cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 1_000_000) {
            // region covers a huge area; fall back to scanning all entries (still conservative)
            for (Long id : entries.keySet()) if (entries.get(id).intersects(region)) out.add(id);
            return new ArrayList<>(out);
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            ArrayList<Long> list = cells.get(pack(x, y, z));
            if (list != null) out.addAll(list);
        }
        for (int i = 0; i < largeObjects.size(); i++) {
            Long id = largeObjects.get(i);
            AABB b = entries.get(id);
            if (b != null && b.intersects(region)) out.add(id);
        }
        return new ArrayList<>(out);
    }

    @Override public void forEach(AABB region, java.util.function.LongConsumer consumer) {
        forEachBox(region.minX(), region.minY(), region.minZ(),
                region.maxX(), region.maxY(), region.maxZ(), consumer);
    }

    @Override public void forEachBox(double minX, double minY, double minZ,
                                     double maxX, double maxY, double maxZ,
                                     java.util.function.LongConsumer consumer) {
        int x0 = floorDiv(minX, cellSize), x1 = floorDiv(maxX, cellSize);
        int y0 = floorDiv(minY, cellSize), y1 = floorDiv(maxY, cellSize);
        int z0 = floorDiv(minZ, cellSize), z1 = floorDiv(maxZ, cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 1_000_000) {
            for (Map.Entry<Long, AABB> e : entries.entrySet()) {
                AABB b = e.getValue();
                if (b.minX() <= maxX && b.maxX() >= minX
                        && b.minY() <= maxY && b.maxY() >= minY
                        && b.minZ() <= maxZ && b.maxZ() >= minZ) consumer.accept(e.getKey());
            }
            return;
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            ArrayList<Long> list = cells.get(pack(x, y, z));
            if (list == null) continue;
            // index loop: no iterator allocation on the per-tick query path
            for (int i = 0; i < list.size(); i++) consumer.accept(list.get(i));
        }
        for (int i = 0; i < largeObjects.size(); i++) {
            Long id = largeObjects.get(i);
            AABB b = entries.get(id);
            if (b != null && b.minX() <= maxX && b.maxX() >= minX
                    && b.minY() <= maxY && b.maxY() >= minY
                    && b.minZ() <= maxZ && b.maxZ() >= minZ) consumer.accept(id);
        }
    }

    @Override public int size() { return entries.size(); }
    public int largeObjectCount() { return largeObjects.size(); }
    public int cellCount() { return cells.size(); }

    /**
     * PHASE-38: small open-addressing long-keyed map with tombstones, used for the grid cells
     * (get is on the per-tick query path and must not box keys). Values must be non-null.
     */
    private static final class LongMap<V> {
        private static final Object TOMBSTONE = new Object();
        private long[] keys = new long[16];
        private Object[] vals = new Object[16];
        private int mask = 15;
        private int size;
        private int used;

        int size() { return size; }

        @SuppressWarnings("unchecked")
        V get(long k) {
            int i = hash(k) & mask;
            while (true) {
                Object v = vals[i];
                if (v == null) return null;
                if (v != TOMBSTONE && keys[i] == k) return (V) v;
                i = (i + 1) & mask;
            }
        }

        void put(long k, V v) {
            if ((used + 1) * 4 > vals.length * 3) rehash();
            int i = hash(k) & mask;
            int firstTomb = -1;
            while (true) {
                Object cur = vals[i];
                if (cur == null) {
                    int slot = firstTomb >= 0 ? firstTomb : i;
                    if (firstTomb >= 0) used--;
                    keys[slot] = k;
                    vals[slot] = v;
                    size++;
                    used++;
                    return;
                }
                if (cur == TOMBSTONE) {
                    if (firstTomb < 0) firstTomb = i;
                } else if (keys[i] == k) {
                    vals[i] = v;
                    return;
                }
                i = (i + 1) & mask;
            }
        }

        void remove(long k) {
            int i = hash(k) & mask;
            while (true) {
                Object cur = vals[i];
                if (cur == null) return;
                if (cur != TOMBSTONE && keys[i] == k) {
                    vals[i] = TOMBSTONE;
                    size--;
                    return;
                }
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
            used = 0;
            for (int i = 0; i < oldK.length; i++) {
                Object v = oldV[i];
                if (v != null && v != TOMBSTONE) put(oldK[i], (V) v);
            }
        }

        private static int hash(long k) {
            long h = k * 0x9E3779B97F4A7C15L;
            h ^= (h >>> 32);
            return (int) h;
        }
    }
}
