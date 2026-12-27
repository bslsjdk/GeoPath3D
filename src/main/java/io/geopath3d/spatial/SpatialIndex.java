package io.geopath3d.spatial;

import io.geopath3d.geometry.AABB;

import java.util.List;
import java.util.function.LongConsumer;

/** Read-only spatial query interface. Query must never miss a candidate that intersects the region. */
public interface SpatialIndex {
    void insert(long id, AABB bounds);
    void remove(long id);
    List<Long> query(AABB region);
    int size();

    /**
     * PHASE-35: allocation-light query for hot paths. Implementations may invoke the consumer
     * more than once for the same id (an object spanning several cells), but must never miss an
     * id whose bounds intersect the region.
     */
    default void forEach(AABB region, LongConsumer consumer) {
        for (Long id : query(region)) consumer.accept(id);
    }

    /**
     * PHASE-38: same as {@link #forEach(AABB, LongConsumer)} with the query region given as a
     * double tuple, so hot callers do not allocate a query AABB. Implementations should
     * override this to avoid materialising the region; the default delegates to forEach.
     */
    default void forEachBox(double minX, double minY, double minZ,
                            double maxX, double maxY, double maxZ, LongConsumer consumer) {
        forEach(AABB.of(minX, minY, minZ, maxX, maxY, maxZ), consumer);
    }
    /** True if this index returns a superset (never misses) of true intersections. */
    default boolean isConservative() { return true; }
}
