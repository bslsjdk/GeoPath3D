package io.geopath3d.dynamic;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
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

    /**
     * PHASE-38: allocation-free boundsOver. The obstacle transform is translation-only, so the
     * world box of a BoxShape at time t is its local box translated by
     * start.translation + velocity * (t - validFrom); the math and the error expansion are
     * identical to boundsOver (same operation order). Non-box shapes fall back to the default.
     */
    @Override public void boundsOverBox(double t0, double t1, double[] out) {
        if (!(shape instanceof BoxShape bs) || !isIdentityRotation(start)) {
            DynamicObstacle.super.boundsOverBox(t0, t1, out);
            return;
        }
        if (t0 > t1 || t0 < validFrom || t1 > validTo) throw new IllegalArgumentException("invalid time range");
        AABB lb = bs.box();
        double sx = start.translation().x(), sy = start.translation().y(), sz = start.translation().z();
        double vx = velocity.x(), vy = velocity.y(), vz = velocity.z();
        double dt0 = t0 - validFrom, dt1 = t1 - validFrom;
        double tx0 = sx + vx * dt0, ty0 = sy + vy * dt0, tz0 = sz + vz * dt0;
        double tx1 = sx + vx * dt1, ty1 = sy + vy * dt1, tz1 = sz + vz * dt1;
        double err = errorRate * (t1 - validFrom);
        double minX = Math.min(lb.minX() + tx0, lb.minX() + tx1) - err;
        double minY = Math.min(lb.minY() + ty0, lb.minY() + ty1) - err;
        double minZ = Math.min(lb.minZ() + tz0, lb.minZ() + tz1) - err;
        double maxX = Math.max(lb.maxX() + tx0, lb.maxX() + tx1) + err;
        double maxY = Math.max(lb.maxY() + ty0, lb.maxY() + ty1) + err;
        double maxZ = Math.max(lb.maxZ() + tz0, lb.maxZ() + tz1) + err;
        // Same validation as the AABB/Vector3 construction path of boundsOver: a non-finite
        // error bound (UNKNOWN) or an overflowing translation must fail loudly, never yield a
        // box that silently compares as "not intersecting".
        if (!Double.isFinite(minX) || !Double.isFinite(minY) || !Double.isFinite(minZ)
                || !Double.isFinite(maxX) || !Double.isFinite(maxY) || !Double.isFinite(maxZ)
                || minX > maxX || minY > maxY || minZ > maxZ)
            throw new IllegalArgumentException("non-finite obstacle bounds");
        out[0] = minX; out[1] = minY; out[2] = minZ;
        out[3] = maxX; out[4] = maxY; out[5] = maxZ;
    }

    /** Same identity-rotation rule as BoxShape.worldBounds (rotation is preserved by transformAt). */
    private static boolean isIdentityRotation(Transform3D t) {
        var r = t.rotation();
        return r.x() == 0 && r.y() == 0 && r.z() == 0 && (r.w() == 1 || r.w() == -1);
    }

    public Vector3 velocity() { return velocity; }

    /**
     * PHASE-42: time-invariant exactly when the velocity is zero, the prediction error does not
     * grow (errorRate == 0) and [t0, t1] stays inside this obstacle's validity window.
     */
    @Override public boolean isTimeInvariant(double t0, double t1) {
        if (!Double.isFinite(t0) || !Double.isFinite(t1) || t0 > t1) return false;
        if (t0 < validFrom || t1 > validTo) return false;
        return velocity.x() == 0.0 && velocity.y() == 0.0 && velocity.z() == 0.0 && errorRate == 0.0;
    }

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
