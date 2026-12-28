package io.geopath3d.dynamic;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

/**
 * A time-varying obstacle. Static obstacles are the special case transformAt(t)=constant.
 * Prediction is valid only within [validFrom, validTo]; beyond it callers MUST treat the
 * obstacle as unknown and use a conservative strategy (never extrapolate as fact).
 */
public interface DynamicObstacle {
    long id();
    Shape3D shape();
    Transform3D transformAt(double time);
    /**
     * Conservative world-space volume occupied over [startTime, endTime]. The built-in
     * implementations already include the prediction error envelope (see {@link #maxErrorOver});
     * a caller that inflates the result again counts the error twice. Callers still check
     * {@link #maxErrorOver} for finiteness so an unknown error bound is never treated as zero.
     */
    AABB boundsOver(double startTime, double endTime);
    double validFrom();
    double validTo();
    /** Conservative positional error bound at time t (>=0); NaN means unknown/unreliable. */
    double errorAt(double time);

    /**
     * Motion capability over [t0,t1]. Returning null or UNKNOWN means the detector MUST report
     * UNSUPPORTED; it must never fall back to "static" (that would silently misclassify motion).
     */
    default MotionSegment motionOver(double t0, double t1) { return MotionSegment.unknown(); }

    /** Conservative max error over [t0,t1]; NaN or Infinity means unknown (not zero). */
    default double maxErrorOver(double t0, double t1) {
        double e = errorAt(t1);
        return Double.isFinite(e) ? e : Double.NaN;
    }

    /**
     * PHASE-38: allocation-free variant of {@link #boundsOver(double, double)} writing
     * {minX,minY,minZ,maxX,maxY,maxZ} into out[0..5]. Same volume and same exceptions as
     * boundsOver; the default delegates to boundsOver, implementations should override it to
     * avoid allocating an AABB per query.
     */
    /**
     * PHASE-42: true only when this obstacle provably occupies the same volume at every time in
     * [t0, t1] (no motion and no error-envelope growth inside its validity window). The temporal
     * planners use this to skip WAIT transitions when waiting cannot change any obstacle state.
     * Unknown/custom obstacles MUST keep the default false so time-expanded search stays on.
     */
    default boolean isTimeInvariant(double t0, double t1) {
        return false;
    }

    default void boundsOverBox(double t0, double t1, double[] out) {
        AABB b = boundsOver(t0, t1);
        out[0] = b.minX(); out[1] = b.minY(); out[2] = b.minZ();
        out[3] = b.maxX(); out[4] = b.maxY(); out[5] = b.maxZ();
    }
}
