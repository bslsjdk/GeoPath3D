package io.geopath3d.spatial;

import io.geopath3d.geometry.AABB;

import java.util.*;

/** Reference O(n) spatial index used to verify the grid index never misses candidates. */
public final class BruteForceSpatialIndex implements SpatialIndex {
    private final Map<Long, AABB> entries = new LinkedHashMap<>();

    @Override public void insert(long id, AABB bounds) {
        if (bounds == null) throw new IllegalArgumentException("bounds required");
        entries.put(id, bounds);
    }
    @Override public void remove(long id) { entries.remove(id); }
    @Override public List<Long> query(AABB region) {
        List<Long> out = new ArrayList<>();
        for (Map.Entry<Long, AABB> e : entries.entrySet()) {
            if (e.getValue().intersects(region)) out.add(e.getKey());
        }
        return out;
    }
    @Override public void forEachBox(double minX, double minY, double minZ,
                                     double maxX, double maxY, double maxZ,
                                     java.util.function.LongConsumer consumer) {
        for (Map.Entry<Long, AABB> e : entries.entrySet()) {
            AABB b = e.getValue();
            if (b.minX() <= maxX && b.maxX() >= minX
                    && b.minY() <= maxY && b.maxY() >= minY
                    && b.minZ() <= maxZ && b.maxZ() >= minZ) consumer.accept(e.getKey());
        }
    }
    @Override public int size() { return entries.size(); }
}
