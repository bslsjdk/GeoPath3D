package io.geopath3d.dynamic;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/** Rigid obstacle moving at constant linear velocity, fixed orientation. Static = velocity 0. */
public final class ConstantVelocityObstacle implements DynamicObstacle {
    private final long id;
    private final Shape3D shape;
    private final Transform3D start;      // transform at validFrom
    private final Vector3 velocity;
    private final double validFrom, validTo;
    private final double errorRate;       // error grows linearly: error(t) = errorRate*(t-validFrom)

    public ConstantVelocityObstacle(long id, Shape3D shape, Transform3D start, Vector3 velocity,
                                    double validFrom, double validTo, double errorRate) {
        if (shape == null || start == null || velocity == null) throw new IllegalArgumentException("arguments required");
        if (!(validTo > validFrom)) throw new IllegalArgumentException("validTo must exceed validFrom");
        if (errorRate < 0) throw new IllegalArgumentException("errorRate must be >= 0");
        this.id = id; this.shape = shape; this.start = start; this.velocity = velocity;
        this.validFrom = validFrom; this.validTo = validTo; this.errorRate = errorRate;
    }

    public static ConstantVelocityObstacle staticObstacle(long id, Shape3D shape, Transform3D transform,
                                                          double validFrom, double validTo) {
        return new ConstantVelocityObstacle(id, shape, transform, Vector3.ZERO, validFrom, validTo, 0);
    }

    @Override public long id() { return id; }
    @Override public Shape3D shape() { return shape; }
    @Override public double validFrom() { return validFrom; }
    @Override public double validTo() { return validTo; }
    @Override public double errorAt(double t) {
        if (t < validFrom || t > validTo) return Double.NaN;
        return errorRate * (t - validFrom);
    }

    @Override public Transform3D transformAt(double t) {
        if (t < validFrom || t > validTo) throw new IllegalArgumentException("time outside prediction window");
        return start.withTranslation(start.translation().add(velocity.scale(t - validFrom)));
    }

    @Override public AABB boundsOver(double t0, double t1) {
        if (t0 > t1 || t0 < validFrom || t1 > validTo) throw new IllegalArgumentException("invalid time range");
        // union of shape bounds at t0 and t1, expanded by max prediction error over the window
        AABB b0 = shape.worldBounds(transformAt(t0));
        AABB b1 = shape.worldBounds(transformAt(t1));
        double err = errorRate * (t1 - validFrom);
        return new AABB(
                new Vector3(Math.min(b0.minX(), b1.minX()) - err, Math.min(b0.minY(), b1.minY()) - err, Math.min(b0.minZ(), b1.minZ()) - err),
                new Vector3(Math.max(b0.maxX(), b1.maxX()) + err, Math.max(b0.maxY(), b1.maxY()) + err, Math.max(b0.maxZ(), b1.maxZ()) + err));
    }

    public Vector3 velocity() { return velocity; }

    @Override public MotionSegment motionOver(double t0, double t1) {
        if (t0 < validFrom || t1 > validTo || t0 > t1) return MotionSegment.unknown();
        // errorRate > 0 means the true position may deviate from the constant-velocity model;
        // that is UNCERTAINTY, not a different motion model - the nominal motion is still linear.
        MotionSegment seg = MotionSegment.constantVelocity(transformAt(t0), velocity, t0, t1);
        return seg.consistentWithTransform(this::transformAt) ? seg : MotionSegment.unknown();
    }

    @Override public double maxErrorOver(double t0, double t1) {
        if (t0 < validFrom || t1 > validTo || t0 > t1) return Double.NaN;
        // errorRate >= 0 => error(t) = errorRate*(t-validFrom) is monotone non-decreasing,
        // so the sup over [t0,t1] is attained at t1.
        return errorRate * (t1 - validFrom);
    }
}
