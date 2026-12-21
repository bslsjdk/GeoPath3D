package io.geopath3d.environment;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.spatial.SpatialIndex;

import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Immutable environment snapshot: revision, collision objects, spatial index and world bounds.
 * The spatial index is built once at snapshot construction and only queried afterwards.
 */
public final class EnvironmentSnapshot {
    private final long revision;
    private final Map<Long, CollisionObject> objects;
    private final SpatialIndex spatialIndex;
    private final AABB worldBounds;

    public EnvironmentSnapshot(long revision, Collection<CollisionObject> objects, SpatialIndex index, AABB worldBounds) {
        if (objects == null) throw new IllegalArgumentException("objects required");
        if (worldBounds == null) throw new IllegalArgumentException("worldBounds required");
        Map<Long, CollisionObject> map = new LinkedHashMap<>();
        for (CollisionObject o : objects) {
            if (o == null) throw new IllegalArgumentException("null object");
            if (map.put(o.id(), o) != null) throw new IllegalArgumentException("duplicate object id " + o.id());
        }
        this.revision = revision;
        this.objects = Collections.unmodifiableMap(map);
        this.worldBounds = worldBounds;
        if (index == null) {
            // Phase-3: cellSize 8 produced 9.46 candidates/query on COMPLEX; 2 produced 0.73.
            // Use 4 as a conservative default (fewer irrelevant candidates without exploding cell
            // count on large objects). Callers can supply a custom index for fine tuning.
            io.geopath3d.spatial.UniformGridSpatialIndex grid = new io.geopath3d.spatial.UniformGridSpatialIndex(4.0);
            for (CollisionObject o : map.values()) grid.insert(o.id(), o.worldBounds());
            this.spatialIndex = grid;
        } else {
            for (CollisionObject o : map.values()) index.insert(o.id(), o.worldBounds());
            this.spatialIndex = index;
        }
    }

    public EnvironmentSnapshot(long revision, Collection<CollisionObject> objects, AABB worldBounds) {
        this(revision, objects, null, worldBounds);
    }

    public long revision() { return revision; }
    public Collection<CollisionObject> objects() { return objects.values(); }
    public CollisionObject object(long id) { return objects.get(id); }
    public int objectCount() { return objects.size(); }
    public SpatialIndex spatialIndex() { return spatialIndex; }
    public AABB worldBounds() { return worldBounds; }
    public boolean containsPoint(Vector3 p) { return worldBounds.contains(p); }
}
