package io.geopath3d.trajectory;

/**
 * Motion parameters for trajectory generation. These live in the TRAJECTORY layer, not the
 * generic core: callers (e.g. a Minecraft adapter) supply game-specific values.
 * Units: speed m/s, acceleration m/s^2, angular speed rad/s.
 */
public final class VelocityProfile {
    private final double maxSpeed;
    private final double maxAccel;
    private final double maxDecel;
    private final double maxTurnRate;      // rad/s
    private final double turnCostWeight;   // dimensionless, for cost reporting

    public VelocityProfile(double maxSpeed, double maxAccel, double maxDecel,
                           double maxTurnRate, double turnCostWeight) {
        if (!(maxSpeed > 0) || !(maxAccel > 0) || !(maxDecel > 0) || !(maxTurnRate > 0)) {
            throw new IllegalArgumentException("speed/accel/decel/turnRate must be > 0");
        }
        this.maxSpeed = maxSpeed; this.maxAccel = maxAccel; this.maxDecel = maxDecel;
        this.maxTurnRate = maxTurnRate; this.turnCostWeight = turnCostWeight;
    }

    public static VelocityProfile defaults() { return new VelocityProfile(5.0, 8.0, 10.0, Math.PI, 1.0); }

    public double maxSpeed() { return maxSpeed; }
    public double maxAccel() { return maxAccel; }
    public double maxDecel() { return maxDecel; }
    public double maxTurnRate() { return maxTurnRate; }
    public double turnCostWeight() { return turnCostWeight; }
}
