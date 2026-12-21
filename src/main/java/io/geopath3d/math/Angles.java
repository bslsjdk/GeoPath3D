package io.geopath3d.math;

/**
 * Angle conventions: radians; yaw=0 looks +Z, increasing yaw turns toward -X; pitch=0 is
 * horizontal, positive pitch looks down. yaw normalized to [-pi, pi).
 */
public final class Angles {
    private Angles() {}

    public static final double HALF_PI = Math.PI / 2.0;

    public static double normalizeYaw(double yaw) {
        if (!Double.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        double twoPi = Math.PI * 2.0;
        double y = yaw % twoPi;
        if (y >= Math.PI) y -= twoPi;
        if (y < -Math.PI) y += twoPi;
        return y;
    }

    public static double clampPitch(double pitch) {
        if (!Double.isFinite(pitch)) throw new IllegalArgumentException("pitch must be finite");
        return Math.max(-HALF_PI, Math.min(HALF_PI, pitch));
    }

    /** Direction vector for yaw/pitch (radians). */
    public static Vector3 direction(double yaw, double pitch) {
        double cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
        return new Vector3(-sy * cp, -sp, cy * cp);
    }

    /** Yaw/pitch for a direction vector; zero vector is rejected. */
    public static double[] yawPitch(Vector3 direction) {
        Vector3 d = direction.normalize(NumericTolerance.DEFAULT);
        double pitch = -Math.asin(Math.max(-1.0, Math.min(1.0, d.y())));
        double yaw = Math.atan2(-d.x(), d.z());
        return new double[]{normalizeYaw(yaw), clampPitch(pitch)};
    }

    public static double wrapAngleDifference(double from, double to) {
        double d = normalizeYaw(to) - normalizeYaw(from);
        return normalizeYaw(d);
    }
}
