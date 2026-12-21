package io.geopath3d.path;

import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.movement.MotionType;

/** One segment of a path: endpoints, motion type, constraints reference, primitive and cost. */
public record PathSegment(Vector3 start, Vector3 end, MotionType type, MotionPrimitive primitive, double cost) {
    public PathSegment {
        if (start == null || end == null || type == null || primitive == null) throw new IllegalArgumentException("segment fields required");
        if (!Double.isFinite(cost) || cost < 0) throw new IllegalArgumentException("cost must be finite and >= 0");
    }
    public static PathSegment translate(Vector3 start, Vector3 end) {
        return new PathSegment(start, end, MotionType.TRANSLATE, MotionPrimitive.translate(start, end), start.distance(end));
    }
    public double length() { return start.distance(end); }
}
