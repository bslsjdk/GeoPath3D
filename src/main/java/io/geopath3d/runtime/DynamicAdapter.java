package io.geopath3d.runtime;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-26 P0-3: the single adaptation boundary between dynamic entity observations and the
 * planning / collision stack:
 *
 *     EntityObservation -> EntityPrediction -> DynamicObstacle
 *
 * Contracts enforced here:
 *  - ABSOLUTE TICK TIME AXIS: transformAt(t)/motionOver(t0,t1)/errorAt(t) use the same absolute
 *    tick coordinates as the observation and the planner. Nothing is re-based.
 *  - ID NAMESPACE: dynamic obstacle ids are {@code DYNAMIC_ID_BASE + entityId} (negative, far
 *    from static obstacle ids which are non-negative and bounded by the snapshot); they are
 *    stable for a given entity and never collide with static ids.
 *  - WORLD/DIMENSION: observations from another world or dimension are filtered out.
 *  - WINDOW: the prediction window is the observation's own [observedTick, validToTick]; an
 *    observation already expired at {@code nowTick} is DROPPED (never extrapolated).
 *  - UNKNOWN stays UNKNOWN: motionOver returns UNKNOWN, maxErrorOver returns NaN, and the CCD
 *    reports UNSUPPORTED. It is never turned into a static obstacle.
 *  - ERROR BOUND enters the narrow phase through maxErrorOver (linear for CONSTANT_VELOCITY,
 *    quadratic for BOUNDED_ACCELERATION, NaN for UNKNOWN).
 *  - IMMUTABLE: the adapter copies the immutable observation fields; no Minecraft object is
 *    referenced and no live collection is retained.
 */
public final class DynamicAdapter {
    /** Dynamic ids are negative and start far below any static obstacle id. */
    public static final long DYNAMIC_ID_BASE = -0x4000_0000_0000_0000L;

    private DynamicAdapter() { }

    /** Stable obstacle id for an entity id: negative, disjoint from static (non-negative) ids. */
    public static long obstacleId(long entityId) {
        // mix entityId so small sequential ids do not map onto a small static-looking value
        long mixed = (entityId * 0x9E3779B97F4A7C15L) ^ (entityId >>> 17);
        long id = DYNAMIC_ID_BASE - Math.floorMod(mixed, 0x1000_0000_0000L);
        return id == 0 ? DYNAMIC_ID_BASE - 1 : id;
    }

    /** Adapts one observation (no filtering). */
    public static DynamicObstacle obstacle(EntityObservation observation) {
        if (observation == null) throw new IllegalArgumentException("observation required");
        return new AdaptedObstacle(observation, observation.predict());
    }

    /**
     * Adapts the observations that belong to {@code (worldToken, dimension)} and are not expired
     * at {@code nowTick}. Observations from another world/dimension or already expired are
     * dropped; UNKNOWN observations are kept (as UNKNOWN obstacles, so the CCD rejects edges).
     */
    public static List<DynamicObstacle> obstacles(List<EntityObservation> observations,
                                                  Object worldToken, String dimension, long nowTick) {
        if (observations == null) return List.of();
        List<DynamicObstacle> out = new ArrayList<>();
        for (EntityObservation o : observations) {
            if (o == null) continue;
            if (worldToken != null && !sameWorld(o.worldToken(), worldToken)) continue;
            if (dimension != null && !dimension.equals(o.dimension())) continue;
            if (o.isExpiredAt(nowTick)) continue; // never extrapolate
            out.add(obstacle(o));
        }
        return out;
    }

    private static boolean sameWorld(Object a, Object b) {
        // reference identity for client world tokens, value equality for strings
        if (a == b) return true;
        if (a instanceof String sa && b instanceof String sb) return sa.equals(sb);
        return a != null && a.equals(b);
    }

    /** Immutable DynamicObstacle view over one prediction. */
    private static final class AdaptedObstacle implements DynamicObstacle {
        private final long id;
        private final Shape3D shape;
        private final long validFrom, validTo;
        private final EntityPrediction prediction;
        private final double errAtFrom;

        AdaptedObstacle(EntityObservation o, EntityPrediction prediction) {
            this.id = obstacleId(o.entityId());
            this.shape = o.shape();
            this.validFrom = prediction.validFromTick();
            this.validTo = prediction.validToTick();
            this.prediction = prediction;
            this.errAtFrom = o.baseError();
        }

        @Override public long id() { return id; }
        @Override public Shape3D shape() { return shape; }
        @Override public double validFrom() { return validFrom; }
        @Override public double validTo() { return validTo; }

        @Override public Transform3D transformAt(double t) {
            if (t < validFrom || t > validTo)
                throw new IllegalArgumentException("time " + t + " outside prediction window ["
                        + validFrom + "," + validTo + "]");
            return prediction.transformAt((long) t);
        }

        @Override public AABB boundsOver(double startTime, double endTime) {
            if (startTime > endTime || startTime < validFrom || endTime > validTo)
                throw new IllegalArgumentException("invalid time range " + startTime + ".." + endTime);
            long a = (long) Math.floor(startTime);
            long b = (long) Math.ceil(endTime);
            return prediction.conservativeBoundsOver(a, b);
        }

        @Override public double errorAt(double time) {
            if (time < validFrom || time > validTo) return Double.NaN;
            return prediction.errorAt((long) time);
        }

        @Override public double maxErrorOver(double t0, double t1) {
            if (t0 > t1 || t0 < validFrom || t1 > validTo) return Double.NaN;
            return prediction.maxErrorOver((long) t0, (long) t1);
        }

        @Override public MotionSegment motionOver(double t0, double t1) {
            if (t0 > t1 || t0 < validFrom || t1 > validTo) return MotionSegment.unknown();
            return prediction.motionOver((long) t0, (long) t1);
        }

        @Override public String toString() {
            return "AdaptedObstacle{id=" + id + ", window=[" + validFrom + "," + validTo + "]}";
        }
    }
}
