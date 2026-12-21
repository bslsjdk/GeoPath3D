package io.geopath3d.dynamic;

import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * Capability contract for an obstacle's motion over a time interval (PHASE-10).
 * Only explicitly declared constant-velocity, fixed-orientation segments are supported by the
 * dynamic CCD. Unknown motion must NOT be silently treated as static.
 */
public final class MotionSegment {
    public enum Kind { STATIC, CONSTANT_VELOCITY, UNKNOWN }

    private final Kind kind;
    private final Transform3D start;     // transform at t0
    private final Vector3 velocity;      // linear velocity (zero for STATIC)
    private final boolean fixedOrientation;
    private final double from, to;

    private MotionSegment(Kind kind, Transform3D start, Vector3 velocity, boolean fixedOrientation,
                          double from, double to) {
        this.kind = kind; this.start = start; this.velocity = velocity;
        this.fixedOrientation = fixedOrientation; this.from = from; this.to = to;
    }

    public static MotionSegment statics(Transform3D start, double from, double to) {
        return new MotionSegment(Kind.STATIC, start, Vector3.ZERO, true, from, to);
    }
    public static MotionSegment constantVelocity(Transform3D start, Vector3 velocity, double from, double to) {
        return new MotionSegment(Kind.CONSTANT_VELOCITY, start, velocity, true, from, to);
    }
    public static MotionSegment unknown() { return new MotionSegment(Kind.UNKNOWN, null, null, false, 0, 0); }

    public Kind kind() { return kind; }
    public boolean supported() { return kind != Kind.UNKNOWN; }
    public boolean isConstantVelocity() { return kind == Kind.CONSTANT_VELOCITY || kind == Kind.STATIC; }
    public Transform3D start() { return start; }
    public Vector3 velocity() { return velocity; }
    public boolean fixedOrientation() { return fixedOrientation; }
    public double from() { return from; }
    public double to() { return to; }

    /** Verify p(t1)-p(t0) == v*(t1-t0) for a constant-velocity segment. */
    public boolean consistentWithTransform(java.util.function.DoubleFunction<Transform3D> transformAt) {
        if (!isConstantVelocity()) return false;
        Transform3D a = transformAt.apply(from), b = transformAt.apply(to);
        Vector3 expected = velocity.scale(to - from);
        Vector3 actual = b.translation().subtract(a.translation());
        return expected.subtract(actual).length() <= 1e-9 * Math.max(1, expected.length());
    }

    public String toString() { return "MotionSegment{" + kind + ", v=" + velocity + ", fixed=" + fixedOrientation + "}"; }
}
