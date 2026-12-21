package io.geopath3d.movement;

import io.geopath3d.geometry.LineSegment3D;
import io.geopath3d.math.Vector3;

import java.util.List;
import java.util.Map;

/**
 * Explicit description of a movement between two reference positions. First version supports
 * fixed-orientation straight translation segments; more complex moves combine several segments.
 */
public record MotionPrimitive(Vector3 start, Vector3 end, MotionType type, List<LineSegment3D> trajectorySegments,
                              double cost, Map<String, String> movementMetadata) {
    public MotionPrimitive {
        if (start == null || end == null || type == null) throw new IllegalArgumentException("start, end and type required");
        if (trajectorySegments == null || trajectorySegments.isEmpty()) {
            trajectorySegments = List.of(new LineSegment3D(start, end));
        } else {
            trajectorySegments = List.copyOf(trajectorySegments);
        }
        if (movementMetadata == null) movementMetadata = Map.of();
        else movementMetadata = Map.copyOf(movementMetadata);
        if (!Double.isFinite(cost) || cost < 0) throw new IllegalArgumentException("cost must be finite and >= 0");
    }

    public static MotionPrimitive translate(Vector3 start, Vector3 end) {
        return new MotionPrimitive(start, end, MotionType.TRANSLATE, List.of(new LineSegment3D(start, end)),
                start.distance(end), Map.of());
    }

    public double length() {
        double sum = 0;
        for (LineSegment3D s : trajectorySegments) sum += s.length();
        return sum;
    }
}
