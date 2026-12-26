package io.geopath3d.environment;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.spatial.SpatialIndex;

import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

/**
 * Immutable environment snapshot: revision, collision objects, spatial index and world bounds.
 * The spatial index is built once at snapshot construction and only queried afterwards.
 */
public final class EnvironmentSnapshot {
    private final long revision;
    private final Map<Long, CollisionObject> objects;
    /** PHASE-35: allocation-free object lookup on hot paths (same entries as {@link #objects}). */
    private final LongObjectMap<CollisionObject> objectIndex;
    private final SpatialIndex spatialIndex;
    private final AABB worldBounds;
    // PHASE-17: lazily built, snapshot-scoped caches. The snapshot is immutable, so derived
    // support data can be computed once and reused across every SupportModel/query on it.
    private volatile List<io.geopath3d.support.SupportSurface> supportSurfacesCache;
    private volatile io.geopath3d.movement.SupportSurfaceIndex supportIndexCache;
    // PHASE-22: position-indexed surface material properties (empty = all unknown).
    private final SurfacePropertyMap surfaceProperties;

    public EnvironmentSnapshot(long revision, Collection<CollisionObject> objects, SpatialIndex index, AABB worldBounds) {
        this(revision, objects, index, worldBounds, SurfacePropertyMap.empty());
    }

    public EnvironmentSnapshot(long revision, Collection<CollisionObject> objects, AABB worldBounds,
                               SurfacePropertyMap surfaceProperties) {
        this(revision, objects, null, worldBounds, surfaceProperties);
    }

    public EnvironmentSnapshot(long revision, Collection<CollisionObject> objects, SpatialIndex index, AABB worldBounds,
                               SurfacePropertyMap surfaceProperties) {
        if (objects == null) throw new IllegalArgumentException("objects required");
        if (worldBounds == null) throw new IllegalArgumentException("worldBounds required");
        Map<Long, CollisionObject> map = new LinkedHashMap<>();
        for (CollisionObject o : objects) {
            if (o == null) throw new IllegalArgumentException("null object");
            if (map.put(o.id(), o) != null) throw new IllegalArgumentException("duplicate object id " + o.id());
        }
        this.revision = revision;
        this.surfaceProperties = surfaceProperties == null ? SurfacePropertyMap.empty() : surfaceProperties;
        this.objects = Collections.unmodifiableMap(map);
        this.objectIndex = new LongObjectMap<>(map);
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
    public CollisionObject object(long id) { return objectIndex.get(id); }
    public int objectCount() { return objects.size(); }
    public SpatialIndex spatialIndex() { return spatialIndex; }
    public AABB worldBounds() { return worldBounds; }
    /** PHASE-22: surface properties at a block position; UNKNOWN when not collected. */
    public SurfaceProperties surfacePropertiesAt(int blockX, int blockY, int blockZ) {
        return surfaceProperties.at(SurfacePropertyMap.pack(blockX, blockY, blockZ));
    }
    public SurfacePropertyMap surfacePropertyMap() { return surfaceProperties; }
    public boolean hasSurfaceProperties() { return surfaceProperties.size() > 0; }
    public boolean containsPoint(Vector3 p) { return worldBounds.contains(p); }

    /** Snapshot-scoped support surface list; built once by the supplied supplier. */
    public List<io.geopath3d.support.SupportSurface> supportSurfaces(
            Supplier<List<io.geopath3d.support.SupportSurface>> builder) {
        List<io.geopath3d.support.SupportSurface> v = supportSurfacesCache;
        if (v == null) {
            synchronized (this) {
                v = supportSurfacesCache;
                if (v == null) {
                    v = List.copyOf(builder.get());
                    supportSurfacesCache = v;
                }
            }
        }
        return v;
    }

    /** Snapshot-scoped spatial index over support surfaces; built once by the supplied supplier. */
    public io.geopath3d.movement.SupportSurfaceIndex supportIndex(
            Supplier<io.geopath3d.movement.SupportSurfaceIndex> builder) {
        io.geopath3d.movement.SupportSurfaceIndex v = supportIndexCache;
        if (v == null) {
            synchronized (this) {
                v = supportIndexCache;
                if (v == null) {
                    v = builder.get();
                    supportIndexCache = v;
                }
            }
        }
        return v;
    }
}
