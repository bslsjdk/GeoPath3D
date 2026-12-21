package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;

/** A shape paired with a rigid transform. The wrapped shape is immutable local geometry. */
public final class TransformedShape implements Shape3D {
    private final Shape3D shape;
    private final Transform3D transform;

    public TransformedShape(Shape3D shape, Transform3D transform) {
        if (shape == null || transform == null) throw new IllegalArgumentException("shape and transform required");
        this.shape = shape;
        this.transform = transform;
    }
    public Shape3D shape() { return shape; }
    public Transform3D transform() { return transform; }
    @Override public AABB localBounds() { return shape.localBounds(); }
    @Override public AABB worldBounds(Transform3D extra) { return shape.worldBounds(transform.compose(extra)); }
}
