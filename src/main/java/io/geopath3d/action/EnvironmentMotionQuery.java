package io.geopath3d.action;

import io.geopath3d.math.Vector3;

/**
 * PHASE-22: position-dependent environment parameters for the per-tick dynamics. The core
 * defines this interface; the adapter answers it from the immutable environment snapshot
 * (never from Minecraft classes). A query that cannot read the material at the real
 * collision-box position returns {@link Surface#UNKNOWN} and the dynamics refuse the step
 * instead of propagating the start block's friction.
 */
public interface EnvironmentMotionQuery {
    /** Environment values for a feet position (the query resolves the real block positions). */
    record Surface(boolean known, double slipperiness, double velocityMultiplier,
                   double jumpVelocityMultiplier, String reason) {
        public static final Surface UNKNOWN = new Surface(false, 0, 0, 0, "environment surface unknown");
        public static Surface of(double slipperiness, double velocityMultiplier, double jumpVelocityMultiplier) {
            return new Surface(true, slipperiness, velocityMultiplier, jumpVelocityMultiplier, null);
        }
        public static Surface unknown(String reason) { return new Surface(false, 0, 0, 0, reason); }
    }

    /**
     * Resolves the surface parameters at the body's current feet position. {@code preMove} is the
     * position before the tick's move (used for friction, input speed and the jump multiplier);
     * the velocity multiplier is queried after the move via {@link #velocityMultiplierAt}.
     */
    Surface atFeet(Vector3 feetPosition);

    /**
     * PHASE-38: primitive-coordinate variant of {@link #atFeet(Vector3)} used by the
     * allocation-free step path. The default delegates to the Vector3 method; implementations
     * that can answer from primitives should override it to avoid a Vector3 per tick.
     */
    default Surface atFeet(double x, double y, double z) {
        return atFeet(new Vector3(x, y, z));
    }

    /**
     * Velocity multiplier of the block the body ends up in after the move (vanilla
     * Entity.getVelocityMultiplier at the post-move position).
     */
    Surface velocityMultiplierAt(Vector3 feetPositionAfterMove);

    /** PHASE-38: primitive-coordinate variant of {@link #velocityMultiplierAt(Vector3)}. */
    default Surface velocityMultiplierAt(double x, double y, double z) {
        return velocityMultiplierAt(new Vector3(x, y, z));
    }

    /** Static parameters: one fixed surface for every position (legacy/static mode). */
    static EnvironmentMotionQuery constant(MotionParameters p) {
        Surface s = Surface.of(p.groundSlipperiness(), p.velocityMultiplier(), 1.0);
        return new EnvironmentMotionQuery() {
            @Override public Surface atFeet(Vector3 feetPosition) { return s; }
            @Override public Surface atFeet(double x, double y, double z) { return s; }
            @Override public Surface velocityMultiplierAt(Vector3 feetPositionAfterMove) { return s; }
            @Override public Surface velocityMultiplierAt(double x, double y, double z) { return s; }
        };
    }
}
