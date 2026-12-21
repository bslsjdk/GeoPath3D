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
    AABB boundsOver(double startTime, double endTime);
    double validFrom();
    double validTo();
    /** Conservative positional error bound at time t (>=0); NaN means unknown/unreliable. */
    double errorAt(double time);
}
