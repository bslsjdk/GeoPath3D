package io.geopath3d.runtime;

import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * PHASE-25: prediction over an entity observation's valid window [validFromTick, validToTick],
 * in MINECRAFT TICKS. All times are absolute ticks on the shared planning time axis.
 *
 * CONSTANT_VELOCITY model: p(t) = p0 + v * (t - t0); error(t) = errorRate * (t - t0).
 * UNKNOWN model: motionOver() returns UNKNOWN (CCD must report UNSUPPORTED — never static);
 * error bounds are NaN; a conservative worst-case travel envelope is available via
 * conservativeBoundsOver() for broad-phase pruning only, never as a safety proof.
 */
public final class EntityPrediction {
    public static final double TICKS_PER_SECOND = 20.0;

    private final EntityObservation o;

    EntityPrediction(EntityObservation observation) { this.o = observation; }

    public long entityId() { return o.entityId(); }
    public long validFromTick() { return o.observedTick(); }
    public long validToTick() { return o.validToTick(); }
    public Vector3 observedVelocity() { return o.velocity(); }
    public Shape3D shape() { return o.shape(); }
    public String motionKind() { return o.motionCapability(); }

    /** seconds = ticks / 20 (explicit unit conversion helper; verified in tests). */
    public double ticksToSeconds(double ticks) { return ticks / TICKS_PER_SECOND; }
    public double secondsToTicks(double seconds) { return seconds * TICKS_PER_SECOND; }

    private void checkTime(long t) {
        if (t < o.observedTick() || t > o.validToTick())
            throw new IllegalArgumentException("time " + t + " outside prediction window ["
                    + o.observedTick() + "," + o.validToTick() + "]");
    }

    /** Nominal transform at absolute tick t (inside window only — no extrapolation). */
    public Transform3D transformAt(long t) {
        checkTime(t);
        double dt = t - o.observedTick();
        return Transform3D.translation(o.position().add(o.velocity().scale(dt)));
    }

    /** Motion capability over [t0,t1]; UNKNOWN outside window or for unproven models. */
    public MotionSegment motionOver(long t0, long t1) {
        if (t0 > t1 || t0 < o.observedTick() || t1 > o.validToTick()
                || !Double.isFinite(o.errorRatePerTick())) {
            return MotionSegment.unknown();
        }
        // PHASE-26: MotionSegment.start is the transform at the INTERVAL START t0, not at the
        // observation instant: p(t0) = p0 + v * (t0 - t_obs).
        Transform3D start = transformAt(t0);
        if (o.velocity().lengthSquared() <= 1e-18) {
            return MotionSegment.statics(start, t0, t1);
        }
        return MotionSegment.constantVelocity(start, o.velocity(), t0, t1);
    }

    /** Conservative positional error at absolute tick t (NaN for UNKNOWN model). */
    public double errorAt(long t) {
        checkTime(t);
        if (!Double.isFinite(o.errorRatePerTick())) return Double.NaN;
        return o.errorRatePerTick() * (t - o.observedTick());
    }

    public double maxErrorOver(long t0, long t1) {
        if (t0 > t1 || t0 < o.observedTick() || t1 > o.validToTick())
            throw new IllegalArgumentException("invalid range " + t0 + ".." + t1);
        if (!Double.isFinite(o.errorRatePerTick())) return Double.NaN;
        return o.errorRatePerTick() * (t1 - o.observedTick());
    }

    /**
     * Broad-phase-only conservative envelope for an UNKNOWN (or any) model over [t0,t1]:
     * the observed speed times the window duration covers worst-case travel in ANY direction,
     * plus the entity's own shape extent. This is a pruning bound, NEVER a safety proof.
     */
    public AABB conservativeBoundsOver(long t0, long t1) {
        if (t0 > t1) throw new IllegalArgumentException("t0 > t1");
        long lo = Math.max(t0, o.observedTick());
        long hi = Math.min(t1, o.validToTick());
        double speed = Math.sqrt(o.velocity().lengthSquared());
        double travel = speed * Math.max(0, hi - lo);
        AABB base = o.boundsAtObservation();
        return new AABB(
                new Vector3(base.minX() - travel, base.minY() - travel, base.minZ() - travel),
                new Vector3(base.maxX() + travel, base.maxY() + travel, base.maxZ() + travel));
    }
}
