package io.geopath3d.environment;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

import java.util.Map;

/** Immutable obstacle entry: unique id, local shape, world transform and optional metadata. */
public record CollisionObject(long id, Shape3D shape, Transform3D transform, Map<String, String> metadata) {
    public CollisionObject {
        if (shape == null || transform == null) throw new IllegalArgumentException("shape and transform required");
        if (metadata == null) metadata = Map.of();
        metadata = Map.copyOf(metadata);
    }
    public CollisionObject(long id, Shape3D shape, Transform3D transform) {
        this(id, shape, transform, Map.of());
    }
    public AABB worldBounds() { return shape.worldBounds(transform); }
}
