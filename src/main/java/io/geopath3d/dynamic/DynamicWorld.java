package io.geopath3d.dynamic;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;

import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Mutable environment manager that publishes immutable snapshots atomically. Readers always
 * obtain a complete snapshot via current(); in-flight planners keep their own reference.
 */
public final class DynamicWorld {
    private final AtomicReference<EnvironmentSnapshot> current;
    private final AABB worldBounds;
    private final Object writeLock = new Object();
    private long nextRevision;

    public DynamicWorld(AABB worldBounds, Collection<CollisionObject> initial) {
        if (worldBounds == null) throw new IllegalArgumentException("worldBounds required");
        this.worldBounds = worldBounds;
        this.nextRevision = 1;
        this.current = new AtomicReference<>(new EnvironmentSnapshot(nextRevision, initial == null ? java.util.List.of() : initial, worldBounds));
    }

    public EnvironmentSnapshot current() { return current.get(); }

    /** Applies a batch of changes and atomically publishes a new revision. */
    public EnvironmentSnapshot apply(Map<Long, CollisionObject> upserts, Collection<Long> removals) {
        synchronized (writeLock) {
            EnvironmentSnapshot old = current.get();
            Map<Long, CollisionObject> next = new LinkedHashMap<>();
            for (CollisionObject o : old.objects()) next.put(o.id(), o);
            if (removals != null) for (Long id : removals) next.remove(id);
            if (upserts != null) for (CollisionObject o : upserts.values()) next.put(o.id(), o);
            EnvironmentSnapshot fresh = new EnvironmentSnapshot(nextRevision + 1, new ArrayList<>(next.values()), worldBounds);
            nextRevision++;
            current.set(fresh);
            return fresh;
        }
    }

    public EnvironmentSnapshot put(CollisionObject o) { return apply(Map.of(o.id(), o), java.util.List.of()); }
    public EnvironmentSnapshot remove(long id) { return apply(Map.of(), java.util.List.of(id)); }

    public EnvironmentSnapshot replaceAll(Collection<CollisionObject> objects) {
        synchronized (writeLock) {
            EnvironmentSnapshot fresh = new EnvironmentSnapshot(nextRevision + 1, objects, worldBounds);
            nextRevision++;
            current.set(fresh);
            return fresh;
        }
    }
}
