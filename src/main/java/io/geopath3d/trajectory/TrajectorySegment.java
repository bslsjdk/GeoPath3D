package io.geopath3d.trajectory;

import io.geopath3d.math.Vector3;

/**
 * Explicit, immutable motion segment (PHASE-11). The SAME segment definition is used by the
 * generator, the validator and the kinematic CCD, so there is exactly one mathematical
 * interpretation of the motion between trajectory points.
 *
 * p(tau) = p0 + v0*tau + 0.5*a*tau^2 ; v(tau) = v0 + a*tau ; 0 <= tau <= dt
 * For CONSTANT_VELOCITY a=0; for STATIONARY v0=a=0.
 */
public final class TrajectorySegment {
    public enum Kind { CONSTANT_VELOCITY, CONSTANT_ACCELERATION, STATIONARY, UNSUPPORTED }

    private final Kind kind;
    private final Vector3 p0, v0, a;
    private final double t0, dt;   // absolute start time and duration

    private TrajectorySegment(Kind kind, Vector3 p0, Vector3 v0, Vector3 a, double t0, double dt) {
        this.kind = kind; this.p0 = p0; this.v0 = v0; this.a = a; this.t0 = t0; this.dt = dt;
    }

    public static TrajectorySegment constantVelocity(Vector3 p0, Vector3 v0, double t0, double dt) {
        if (dt <= 0 || !finite(p0) || !finite(v0)) throw new IllegalArgumentException("invalid constant-velocity segment");
        return new TrajectorySegment(Kind.CONSTANT_VELOCITY, p0, v0, Vector3.ZERO, t0, dt);
    }
    public static TrajectorySegment constantAcceleration(Vector3 p0, Vector3 v0, Vector3 a, double t0, double dt) {
        if (dt <= 0 || !finite(p0) || !finite(v0) || !finite(a)) throw new IllegalArgumentException("invalid constant-acceleration segment");
        return new TrajectorySegment(Kind.CONSTANT_ACCELERATION, p0, v0, a, t0, dt);
    }
    public static TrajectorySegment stationary(Vector3 p, double t0, double dt) {
        if (dt <= 0 || !finite(p)) throw new IllegalArgumentException("invalid stationary segment");
        return new TrajectorySegment(Kind.STATIONARY, p, Vector3.ZERO, Vector3.ZERO, t0, dt);
    }
    public static TrajectorySegment unsupported() {
        return new TrajectorySegment(Kind.UNSUPPORTED, null, null, null, 0, 0);
    }

    public Kind kind() { return kind; }
    public boolean supported() { return kind != Kind.UNSUPPORTED; }
    public Vector3 p0() { return p0; }
    public Vector3 v0() { return v0; }
    public Vector3 a() { return a; }
    public double t0() { return t0; }
    public double dt() { return dt; }
    public double t1() { return t0 + dt; }
    public Vector3 p1() { return positionAt(t1()); }
    public Vector3 v1() { return velocityAt(t1()); }

    /** Position at absolute time t (clamped to [t0,t1]). */
    public Vector3 positionAt(double t) {
        double tau = tau(t);
        return p0.add(v0.scale(tau)).add(a.scale(0.5 * tau * tau));
    }
    public Vector3 velocityAt(double t) {
        return v0.add(a.scale(tau(t)));
    }
    private double tau(double t) {
        if (t <= t0) return 0;
        if (t >= t1()) return dt;
        return t - t0;
    }

    /** Split this segment at absolute time tm (t0 < tm < t1). Returns [left,right]. */
    public TrajectorySegment[] split(double tm) {
        if (!supported() || tm <= t0 || tm >= t1()) throw new IllegalArgumentException("split time outside segment");
        Vector3 pm = positionAt(tm), vm = velocityAt(tm);
        TrajectorySegment left = new TrajectorySegment(kind, p0, v0, a, t0, tm - t0);
        TrajectorySegment right = new TrajectorySegment(kind, pm, vm, a, tm, t1() - tm);
        return new TrajectorySegment[]{left, right};
    }

    /** Average (displacement) velocity over this segment - used by conservative CCD. */
    public Vector3 averageVelocity() { return p1().subtract(p0()).scale(1.0 / dt); }

    private static boolean finite(Vector3 v) {
        return v != null && Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }
    public String toString() { return "Seg{" + kind + ", t0=" + t0 + ", dt=" + dt + ", p0=" + p0 + ", v0=" + v0 + ", a=" + a + "}"; }
}
