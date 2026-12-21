package io.geopath3d.view;

import io.geopath3d.math.Angles;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Vector3;

/**
 * Immutable observation direction. Wraps yaw/pitch with the project convention
 * (yaw=0 -> +Z, increasing yaw turns toward -X, pitch>0 looks down). Keeps forward/up/right
 * derived vectors; right is built from a stable world reference to avoid degeneration near
 * vertical look directions.
 */
public record ViewDirection(double yaw, double pitch) {
    private static final NumericTolerance T = NumericTolerance.DEFAULT;

    public ViewDirection {
        yaw = Angles.normalizeYaw(yaw);
        pitch = Angles.clampPitch(pitch);
    }

    public static ViewDirection of(double yaw, double pitch) { return new ViewDirection(yaw, pitch); }
    public static ViewDirection fromVector(Vector3 direction) {
        double[] yp = Angles.yawPitch(direction);
        return new ViewDirection(yp[0], yp[1]);
    }

    public Vector3 forward() { return Angles.direction(yaw, pitch); }

    /** Right vector: cross(forward, worldUp), with a fallback when forward is nearly vertical. */
    public Vector3 right() {
        Vector3 f = forward();
        Vector3 wu = Vector3.UNIT_Y;
        if (Math.abs(f.dot(wu)) > 1.0 - 1e-6) {
            // near vertical: use a fixed horizontal reference instead of a degenerate cross product
            return new Vector3(1, 0, 0);
        }
        Vector3 r = f.cross(wu);
        Vector3 n = r.tryNormalize(T);
        return n != null ? n : new Vector3(1, 0, 0);
    }

    public Vector3 up() {
        Vector3 r = right();
        Vector3 u = r.cross(forward());
        Vector3 n = u.tryNormalize(T);
        return n != null ? n : Vector3.UNIT_Y;
    }

    /** Shortest signed rotation from this direction to another; returns {dYaw, dPitch}. */
    public double[] deltaTo(ViewDirection other) {
        return new double[]{
                Angles.wrapAngleDifference(yaw, other.yaw),
                other.pitch - pitch
        };
    }

    public ViewDirection rotate(double dYaw, double dPitch) {
        return new ViewDirection(yaw + dYaw, pitch + dPitch);
    }

    /** Slerp-like interpolation through quaternion axis-angle from this direction to other. */
    public ViewDirection interpolate(ViewDirection other, double t) {
        if (!(t >= 0.0 && t <= 1.0)) throw new IllegalArgumentException("t must be in [0,1]");
        Quaternion qa = Quaternion.fromAxisAngle(Vector3.UNIT_Y, -yaw)
                .multiply(Quaternion.fromAxisAngle(Vector3.UNIT_X, -pitch));
        Quaternion qb = Quaternion.fromAxisAngle(Vector3.UNIT_Y, -other.yaw)
                .multiply(Quaternion.fromAxisAngle(Vector3.UNIT_X, -other.pitch));
        Quaternion q = Quaternion.slerp(qa, qb, t);
        Vector3 f = q.rotate(new Vector3(0, 0, 1));
        return fromVector(f);
    }

    public boolean approxEquals(ViewDirection o) {
        return Angles.wrapAngleDifference(yaw, o.yaw) <= T.angularTolerance()
                && Math.abs(pitch - o.pitch) <= T.angularTolerance();
    }
}
