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
    private final double errorRatePerTick;    // linear velocity error per tick (>=0); NaN = unknown
    private final double baseError;           // positional error at the observation instant
    private final double accelBound;          // per-tick acceleration upper bound (model B; 0 for A)
    private final String model;
    private String unknownReason = ""; // diagnostic reason when model is UNKNOWN
    private volatile EntityPrediction cachedPrediction; // PHASE-37: immutable prediction reused across ticks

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
        // NaN is the UNKNOWN error-model marker; any other non-finite or negative rate would
        // let the error envelope shrink below zero / overflow and is rejected.
        if (!Double.isNaN(errorRatePerTick)
                && (!Double.isFinite(errorRatePerTick) || errorRatePerTick < 0)) {
            throw new IllegalArgumentException("errorRatePerTick must be finite >= 0 or NaN");
        }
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
        this.baseError = 0.0;
        this.accelBound = 0.0;
        this.model = Double.isFinite(errorRatePerTick) ? "CONSTANT_VELOCITY" : "UNKNOWN";
    }

    private EntityObservation(long entityId, String entityType, Shape3D shape, Vector3 position,
                              Vector3 velocity, long observedTick, Object worldToken, String dimension,
                              long validToTick, double baseError, double velocityError, double accelBound,
                              String model) {
        this.entityId = entityId;
        this.entityType = entityType;
        this.shape = shape;
        this.position = position;
        this.velocity = velocity;
        this.observedTick = observedTick;
        this.worldToken = worldToken;
        this.dimension = dimension;
        this.validToTick = validToTick;
        this.errorRatePerTick = velocityError;
        this.baseError = baseError;
        this.accelBound = accelBound;
        this.model = model;
    }

    /**
     * PHASE-26: model B — bounded acceleration. Nominal motion is still constant velocity, but
     * the error envelope grows quadratically: e(dt) = baseError + velocityError*dt
     * + 0.5*accelBound*dt^2. Requires a proven finite acceleration bound (a_max > 0).
     */
    public static EntityObservation boundedAcceleration(long entityId, String entityType, Shape3D shape,
                                                        Vector3 position, Vector3 velocity, long observedTick,
                                                        Object worldToken, String dimension, long validToTick,
                                                        double baseError, double velocityError,
                                                        double accelBound) {
        if (!(accelBound > 0) || !Double.isFinite(accelBound) || !Double.isFinite(baseError)
                || !Double.isFinite(velocityError) || baseError < 0 || velocityError < 0)
            throw new IllegalArgumentException("bounded acceleration requires finite non-negative errors and accelBound > 0");
        if (entityType == null || shape == null || position == null || velocity == null
                || worldToken == null || dimension == null)
            throw new IllegalArgumentException("arguments required");
        if (validToTick < observedTick) throw new IllegalArgumentException("validToTick before observedTick");
        return new EntityObservation(entityId, entityType, shape, position, velocity, observedTick,
                worldToken, dimension, validToTick, baseError, velocityError, accelBound,
                "BOUNDED_ACCELERATION");
    }

    /** Builds an observation from a tracker classification (UNKNOWN stays UNKNOWN). */
    public static EntityObservation fromClassification(long entityId, String entityType, Shape3D shape,
                                                       Vector3 position, Vector3 velocity, long observedTick,
                                                       Object worldToken, String dimension, long validToTick,
                                                       EntityMotionTracker.Classification c) {
        if (c == null || c.model() == EntityMotionTracker.Model.UNKNOWN
                || !Double.isFinite(c.baseError()) || !Double.isFinite(c.velocityError())
                || !Double.isFinite(c.accelBound())) {
            EntityObservation u = unknownMotion(entityId, entityType, shape, position, velocity, observedTick,
                    worldToken, dimension);
            u.unknownReason = c == null ? "no classification" : String.valueOf(c.reason());
            return u;
        }
        if (c.model() == EntityMotionTracker.Model.CONSTANT_VELOCITY)
            return new EntityObservation(entityId, entityType, shape, position, velocity, observedTick,
                    worldToken, dimension, validToTick, c.baseError(), c.velocityError(), 0.0,
                    "CONSTANT_VELOCITY");
        return boundedAcceleration(entityId, entityType, shape, position, velocity, observedTick,
                worldToken, dimension, validToTick, c.baseError(), c.velocityError(), c.accelBound());
    }

    public double baseError() { return baseError; }
    public double accelBound() { return accelBound; }
    public String model() { return model; }
    public String unknownReason() { return unknownReason; }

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
    public String motionCapability() { return model; }

    /**
     * Builds the prediction over [observedTick, validToTick]. Refuses when already expired at
     * {@code nowTick} (the caller must re-observe; no extrapolation of stale data).
     */
    public EntityPrediction predict(long nowTick) {
        if (nowTick > validToTick) {
            throw new IllegalStateException("observation expired at tick " + nowTick
                    + " (validTo " + validToTick + "); re-observe required");
        }
        EntityPrediction p = cachedPrediction;
        if (p == null) {
            p = new EntityPrediction(this);
            cachedPrediction = p;
        }
        return p;
    }

    public EntityPrediction predict() { return predict(observedTick); }

    /** Conservative AABB of the entity at the observation instant (shape around position). */
    public AABB boundsAtObservation() {
        return shape.worldBounds(Transform3D.translation(position));
    }
}
