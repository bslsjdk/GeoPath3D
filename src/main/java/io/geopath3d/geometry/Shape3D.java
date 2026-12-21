package io.geopath3d.geometry;

import io.geopath3d.math.Transform3D;

/** Base type for every geometric collision shape. Shapes are immutable local-space descriptions. */
public interface Shape3D {
    /** Local-space axis-aligned bounds; may be degenerate (zero volume). */
    AABB localBounds();

    /** World-space axis-aligned bounds under the given transform. */
    AABB worldBounds(Transform3D transform);

    default Shape3D transformed(Transform3D transform) {
        return new TransformedShape(this, transform);
    }
}
