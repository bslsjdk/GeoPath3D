package io.geopath3d.environment;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

import java.util.Map;
import java.util.Objects;

/**
 * Immutable obstacle entry: unique id, local shape, world transform and optional metadata.
 * (PHASE-28: class with identical record-style API so the derived world AABB is computed once
 * and reused — worldBounds() was recomputed with allocations on every spatial query.)
 */
public final class CollisionObject {
    private final long id;
    private final Shape3D shape;
    private final Transform3D transform;
    private final Map<String, String> metadata;
    private volatile AABB cachedWorldBounds;

    public CollisionObject(long id, Shape3D shape, Transform3D transform, Map<String, String> metadata) {
        if (shape == null || transform == null) throw new IllegalArgumentException("shape and transform required");
        if (metadata == null) metadata = Map.of();
        this.id = id;
        this.shape = shape;
        this.transform = transform;
        this.metadata = Map.copyOf(metadata);
    }
    public CollisionObject(long id, Shape3D shape, Transform3D transform) {
        this(id, shape, transform, Map.of());
    }
    public long id() { return id; }
    public Shape3D shape() { return shape; }
    public Transform3D transform() { return transform; }
    public Map<String, String> metadata() { return metadata; }

    public AABB worldBounds() {
        AABB b = cachedWorldBounds;
        if (b == null) { b = shape.worldBounds(transform); cachedWorldBounds = b; }
        return b;
    }

    @Override public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof CollisionObject c)) return false;
        return id == c.id && shape.equals(c.shape) && transform.equals(c.transform) && metadata.equals(c.metadata);
    }
    @Override public int hashCode() { return Objects.hash(id, shape, transform, metadata); }
    @Override public String toString() {
        return "CollisionObject[id=" + id + ", shape=" + shape + ", transform=" + transform + ", metadata=" + metadata + "]";
    }
}
