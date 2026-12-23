package io.geopath3d.path;

import io.geopath3d.action.Action;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.movement.MotionType;

/**
 * One segment of a path: endpoints, motion type, constraints reference, primitive and cost.
 * PHASE-21: a segment may carry the validated {@link Action} that produced it (per-tick
 * trajectory, start/end state and velocities). When action is null the segment is the earlier
 * straight translation and is validated as before.
 */
public record PathSegment(Vector3 start, Vector3 end, MotionType type, MotionPrimitive primitive,
                          double cost, Action action) {
    public PathSegment {
        if (start == null || end == null || type == null || primitive == null) throw new IllegalArgumentException("segment fields required");
        if (!Double.isFinite(cost) || cost < 0) throw new IllegalArgumentException("cost must be finite and >= 0");
    }

    /** Compatibility constructor: a plain translation segment without an action. */
    public PathSegment(Vector3 start, Vector3 end, MotionType type, MotionPrimitive primitive, double cost) {
        this(start, end, type, primitive, cost, null);
    }

    public static PathSegment translate(Vector3 start, Vector3 end) {
        return new PathSegment(start, end, MotionType.TRANSLATE, MotionPrimitive.translate(start, end), start.distance(end), null);
    }

    /** Segment carrying a validated action; the primitive follows the action's tick trajectory. */
    public static PathSegment ofAction(Action action) {
        if (action == null) throw new IllegalArgumentException("action required");
        java.util.List<io.geopath3d.geometry.LineSegment3D> lines = new java.util.ArrayList<>();
        java.util.List<Vector3> pts = action.trajectory().positions();
        for (int i = 1; i < pts.size(); i++) {
            if (!pts.get(i - 1).equals(pts.get(i))) lines.add(new io.geopath3d.geometry.LineSegment3D(pts.get(i - 1), pts.get(i)));
        }
        if (lines.isEmpty()) lines.add(new io.geopath3d.geometry.LineSegment3D(action.start(), action.end()));
        MotionPrimitive primitive = new MotionPrimitive(action.start(), action.end(), MotionType.TRANSLATE,
                lines, action.cost(), action.params());
        return new PathSegment(action.start(), action.end(), MotionType.TRANSLATE, primitive, action.cost(), action);
    }

    public boolean hasAction() { return action != null; }
    public double length() { return start.distance(end); }
}
