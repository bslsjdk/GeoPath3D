package io.geopath3d.spatial;

import io.geopath3d.geometry.AABB;

import java.util.List;

/** Read-only spatial query interface. Query must never miss a candidate that intersects the region. */
public interface SpatialIndex {
    void insert(long id, AABB bounds);
    void remove(long id);
    List<Long> query(AABB region);
    int size();
    /** True if this index returns a superset (never misses) of true intersections. */
    default boolean isConservative() { return true; }
}
