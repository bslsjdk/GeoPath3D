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
    private final Map<CellKey, Set<Long>> cells = new HashMap<>();
    private final Map<Long, AABB> entries = new LinkedHashMap<>();
    private final Map<Long, List<CellKey>> objectCells = new HashMap<>();
    private final Set<Long> largeObjects = new LinkedHashSet<>();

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
            largeObjects.add(id);
            return;
        }
        List<CellKey> keys = new ArrayList<>((int) count);
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            CellKey k = new CellKey(x, y, z);
            keys.add(k);
            cells.computeIfAbsent(k, kk -> new HashSet<>()).add(id);
        }
        objectCells.put(id, keys);
    }

    @Override public void remove(long id) {
        if (!entries.containsKey(id)) return;
        entries.remove(id);
        largeObjects.remove(id);
        List<CellKey> keys = objectCells.remove(id);
        if (keys != null) {
            for (CellKey k : keys) {
                Set<Long> set = cells.get(k);
                if (set != null) {
                    set.remove(id);
                    if (set.isEmpty()) cells.remove(k);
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
            Set<Long> set = cells.get(new CellKey(x, y, z));
            if (set != null) out.addAll(set);
        }
        for (Long id : largeObjects) {
            AABB b = entries.get(id);
            if (b != null && b.intersects(region)) out.add(id);
        }
        return new ArrayList<>(out);
    }

    @Override public void forEach(AABB region, java.util.function.LongConsumer consumer) {
        int x0 = floorDiv(region.minX(), cellSize), x1 = floorDiv(region.maxX(), cellSize);
        int y0 = floorDiv(region.minY(), cellSize), y1 = floorDiv(region.maxY(), cellSize);
        int z0 = floorDiv(region.minZ(), cellSize), z1 = floorDiv(region.maxZ(), cellSize);
        long count = (long) (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (count > 1_000_000) {
            for (Map.Entry<Long, AABB> e : entries.entrySet())
                if (e.getValue().intersects(region)) consumer.accept(e.getKey());
            return;
        }
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
            Set<Long> set = cells.get(new CellKey(x, y, z));
            if (set != null) for (Long id : set) consumer.accept(id);
        }
        for (Long id : largeObjects) {
            AABB b = entries.get(id);
            if (b != null && b.intersects(region)) consumer.accept(id);
        }
    }

    @Override public int size() { return entries.size(); }
    public int largeObjectCount() { return largeObjects.size(); }
    public int cellCount() { return cells.size(); }
}
