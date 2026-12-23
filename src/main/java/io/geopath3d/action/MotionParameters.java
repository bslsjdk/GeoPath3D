package io.geopath3d.action;

/**
 * PHASE-21: per-tick motion parameters. The core has NO game defaults baked in; the caller
 * (Fabric adapter) reads the real values from the live player/world and passes them in. The
 * static {@link #minecraftDefaults()} is only a named reference set for tests and tools.
 *
 * The step function follows the observed Minecraft 1.21.1 order (LivingEntity.tickMovement ->
 * travel -> Entity.move):
 *   1. zero velocity components with |v| &lt; threshold (0 disables the vanilla clamp),
 *   2. jump impulse when jumping and on ground (sets vy = jumpVelocity),
 *   3. friction f = onGround ? slipperiness*horizontalDrag : horizontalDrag,
 *      speed = onGround ? groundSpeed*groundSpeedFactor/(f^3) : (sprint ? sprintAirSpeed : airSpeed),
 *      velocity += movementInputToVelocity(input, speed, yaw),
 *   4. move with collision resolution Y -> (larger horizontal axis) -> (other horizontal axis),
 *      including auto-step (heights within stepHeight that increase horizontal displacement),
 *      horizontal blocking zeroes the blocked velocity component; y is untouched,
 *   5. vy -= gravity, velocity = (vx*f, vy*verticalDrag, vz*f), velocity *= velocityMultiplier.
 */
public record MotionParameters(
        double gravity,
        double verticalDrag,
        double horizontalDrag,
        double groundSlipperiness,
        double groundSpeed,
        double groundSpeedFactor,
        double airSpeed,
        double sprintAirSpeed,
        double jumpVelocity,
        double sprintJumpBoost,
        double stepHeight,
        double velocityMultiplier,
        double velocityZeroThreshold,
        double inputScale,
        int jumpCooldownTicks) {

    public MotionParameters {
        requireNonNegative("gravity", gravity);
        requireUnitRange("verticalDrag", verticalDrag);
        requireUnitRange("horizontalDrag", horizontalDrag);
        if (!(groundSlipperiness > 0) || groundSlipperiness > 1.5)
            throw new IllegalArgumentException("groundSlipperiness out of range: " + groundSlipperiness);
        requireNonNegative("groundSpeed", groundSpeed);
        requireNonNegative("groundSpeedFactor", groundSpeedFactor);
        requireNonNegative("airSpeed", airSpeed);
        requireNonNegative("sprintAirSpeed", sprintAirSpeed);
        requireNonNegative("jumpVelocity", jumpVelocity);
        requireNonNegative("sprintJumpBoost", sprintJumpBoost);
        requireNonNegative("stepHeight", stepHeight);
        requireNonNegative("velocityMultiplier", velocityMultiplier);
        requireNonNegative("velocityZeroThreshold", velocityZeroThreshold);
        if (!Double.isFinite(inputScale) || inputScale <= 0 || inputScale > 1)
            throw new IllegalArgumentException("inputScale must be in (0, 1]");
        if (jumpCooldownTicks < 0) throw new IllegalArgumentException("jumpCooldownTicks must be >= 0");
    }

    private static void requireNonNegative(String name, double v) {
        if (!Double.isFinite(v) || v < 0) throw new IllegalArgumentException(name + " must be finite and >= 0");
    }

    private static void requireUnitRange(String name, double v) {
        if (!Double.isFinite(v) || v <= 0 || v > 1) throw new IllegalArgumentException(name + " must be in (0, 1]");
    }

    /** Reference values matching vanilla Minecraft 1.21.1 for an unmodified player on default ground. */
    public static MotionParameters minecraftDefaults() {
        return new MotionParameters(
                0.08, 0.9800000190734863, 0.91, 0.6, 0.1, 0.21600002, 0.02, 0.025999999,
                0.42, 0.2, 0.6, 1.0, 0.003, 0.98, 10);
    }

    public MotionParameters withSlipperiness(double slip) {
        return new MotionParameters(gravity, verticalDrag, horizontalDrag, slip, groundSpeed, groundSpeedFactor,
                airSpeed, sprintAirSpeed, jumpVelocity, sprintJumpBoost, stepHeight, velocityMultiplier,
                velocityZeroThreshold, inputScale, jumpCooldownTicks);
    }

    public MotionParameters withStepHeight(double h) {
        return new MotionParameters(gravity, verticalDrag, horizontalDrag, groundSlipperiness, groundSpeed,
                groundSpeedFactor, airSpeed, sprintAirSpeed, jumpVelocity, sprintJumpBoost, h,
                velocityMultiplier, velocityZeroThreshold, inputScale, jumpCooldownTicks);
    }

    public MotionParameters withJumpVelocity(double v) {
        return new MotionParameters(gravity, verticalDrag, horizontalDrag, groundSlipperiness, groundSpeed,
                groundSpeedFactor, airSpeed, sprintAirSpeed, v, sprintJumpBoost, stepHeight,
                velocityMultiplier, velocityZeroThreshold, inputScale, jumpCooldownTicks);
    }

    public MotionParameters withVelocityZeroThreshold(double t) {
        return new MotionParameters(gravity, verticalDrag, horizontalDrag, groundSlipperiness, groundSpeed,
                groundSpeedFactor, airSpeed, sprintAirSpeed, jumpVelocity, sprintJumpBoost, stepHeight,
                velocityMultiplier, t, inputScale, jumpCooldownTicks);
    }

    /** Friction factor applied by the game after the move: on ground slipperiness*horizontalDrag. */
    public double groundFriction() { return groundSlipperiness * horizontalDrag; }

    /** Per-tick input velocity added on ground before friction (vanilla getMovementSpeed). */
    public double effectiveGroundSpeed() {
        return groundSpeed * groundSpeedFactor / (groundSlipperiness * groundSlipperiness * groundSlipperiness);
    }
}
