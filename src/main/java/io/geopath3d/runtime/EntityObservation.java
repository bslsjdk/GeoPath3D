package io.geopath3d.runtime;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * PHASE-25: immutable snapshot of ONE dynamic entity, captured on the Minecraft client thread
 * and passed into the core as plain data (no Minecraft types cross this boundary).
 *
 * Time unit: MINECRAFT TICKS everywhere (1 tick = 1/20 s = 0.05 s). Velocities are BLOCKS PER
 * TICK (as returned by Entity.getVelocity() divided per-tick semantics of vanilla movement).
 *
 * Motion capability contract:
 *  - CONSTANT_VELOCITY: only when the adapter has proven a stable velocity model (see
 *    MotionCapability); prediction error grows linearly with horizon (errorRate per tick).
 *  - UNKNOWN: adapter could not prove a model; the prediction still records the OBSERVED
 *    velocity (never zeroed) but motionOver() is UNKNOWN and maxErrorOver is NaN — the CCD
 *    must report UNSUPPORTED. A conservative space envelope is available on explicit request
 *    via EntityPrediction.conservativeBoundsOver (|v| * dt worst-case travel), but it is NEVER
 *    used to prove safety by itself.
 *  - EXPIRED: query time beyond validToTick is rejected (no extrapolation ever).
 */
public final class EntityObservation {
    private final long entityId;
    private final String entityType;
    private final Shape3D shape;              // world-axis-aligned local box (centred on position)
    private final Vector3 position;           // feet centre at observedTick
    private final Vector3 velocity;           // blocks per tick
    private final long observedTick;
    private final Object worldToken;
    private final String dimension;
    private final long validToTick;           // prediction horizon end (inclusive)
    private final double errorRatePerTick;    // >= 0; NaN means model unknown

    public EntityObservation(long entityId, String entityType, Shape3D shape, Vector3 position,
                             Vector3 velocity, long observedTick, Object worldToken, String dimension,
                             long validToTick, double errorRatePerTick) {
        if (entityType == null || shape == null || position == null || velocity == null
                || worldToken == null || dimension == null) {
            throw new IllegalArgumentException("arguments required");
        }
        if (!Double.isFinite(position.x()) || !Double.isFinite(position.y()) || !Double.isFinite(position.z())
                || !Double.isFinite(velocity.x()) || !Double.isFinite(velocity.y()) || !Double.isFinite(velocity.z())) {
            throw new IllegalArgumentException("non-finite position/velocity");
        }
        if (validToTick < observedTick) throw new IllegalArgumentException("validToTick before observedTick");
        this.entityId = entityId;
        this.entityType = entityType;
        this.shape = shape;
        this.position = position;
        this.velocity = velocity;
        this.observedTick = observedTick;
        this.worldToken = worldToken;
        this.dimension = dimension;
        this.validToTick = validToTick;
        this.errorRatePerTick = errorRatePerTick;
    }

    /** Factory for an entity whose motion model could NOT be proven (never treated as static). */
    public static EntityObservation unknownMotion(long entityId, String entityType, Shape3D shape,
                                                  Vector3 position, Vector3 velocity, long observedTick,
                                                  Object worldToken, String dimension) {
        return new EntityObservation(entityId, entityType, shape, position, velocity, observedTick,
                worldToken, dimension, observedTick + 20, Double.NaN);
    }

    public long entityId() { return entityId; }
    public String entityType() { return entityType; }
    public Shape3D shape() { return shape; }
    public Vector3 position() { return position; }
    public Vector3 velocity() { return velocity; }
    public long observedTick() { return observedTick; }
    public Object worldToken() { return worldToken; }
    public String dimension() { return dimension; }
    public long validToTick() { return validToTick; }
    public double errorRatePerTick() { return errorRatePerTick; }

    public boolean isExpiredAt(long tick) { return tick > validToTick; }

    /** Motion capability classification for diagnostics and search gating. */
    public String motionCapability() {
        return Double.isFinite(errorRatePerTick) ? "CONSTANT_VELOCITY" : "UNKNOWN";
    }

    /**
     * Builds the prediction over [observedTick, validToTick]. Refuses when already expired at
     * {@code nowTick} (the caller must re-observe; no extrapolation of stale data).
     */
    public EntityPrediction predict(long nowTick) {
        if (nowTick > validToTick) {
            throw new IllegalStateException("observation expired at tick " + nowTick
                    + " (validTo " + validToTick + "); re-observe required");
        }
        return new EntityPrediction(this);
    }

    public EntityPrediction predict() { return predict(observedTick); }

    /** Conservative AABB of the entity at the observation instant (shape around position). */
    public AABB boundsAtObservation() {
        return shape.worldBounds(Transform3D.translation(position));
    }
}
