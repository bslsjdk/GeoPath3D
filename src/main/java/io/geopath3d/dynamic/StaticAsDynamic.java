package io.geopath3d.dynamic;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

/** Adapts a static collision object to the DynamicObstacle contract (zero velocity, zero error). */
public final class StaticAsDynamic implements DynamicObstacle {
    private final long id;
    private final Shape3D shape;
    private final Transform3D pose;
    private final double from, to;

    public StaticAsDynamic(long id, Shape3D shape, Transform3D pose, double from, double to) {
        if (shape == null || pose == null || !(to > from)) throw new IllegalArgumentException("arguments required");
        this.id = id; this.shape = shape; this.pose = pose; this.from = from; this.to = to;
    }

    public long id() { return id; }
    public Shape3D shape() { return shape; }
    public Transform3D transformAt(double t) { return pose; }
    public AABB boundsOver(double a, double b) { return shape.worldBounds(pose); }
    public double validFrom() { return from; }
    public double validTo() { return to; }
    public double errorAt(double t) { return 0; }
    public MotionSegment motionOver(double a, double b) { return MotionSegment.statics(pose, a, b); }
    public double maxErrorOver(double a, double b) { return 0; }
}
