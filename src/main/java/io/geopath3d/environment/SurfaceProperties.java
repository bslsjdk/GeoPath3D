package io.geopath3d.environment;

/**
 * PHASE-22: position-dependent block surface properties that affect movement physics. The
 * core never reads Minecraft block classes; the adapter fills these values from the live block
 * state. A property that could not be read is UNKNOWN (never silently defaulted).
 */
public record SurfaceProperties(boolean known, double slipperiness, double velocityMultiplier,
                                double jumpVelocityMultiplier, double stepHeight) {
    public SurfaceProperties {
        if (known) {
            if (!Double.isFinite(slipperiness) || slipperiness <= 0 || slipperiness > 1.5)
                throw new IllegalArgumentException("slipperiness out of range: " + slipperiness);
            if (!Double.isFinite(velocityMultiplier) || velocityMultiplier <= 0)
                throw new IllegalArgumentException("velocityMultiplier must be > 0");
            if (!Double.isFinite(jumpVelocityMultiplier) || jumpVelocityMultiplier <= 0)
                throw new IllegalArgumentException("jumpVelocityMultiplier must be > 0");
            if (!Double.isFinite(stepHeight) || stepHeight < 0)
                throw new IllegalArgumentException("stepHeight must be >= 0");
        }
    }

    public static final SurfaceProperties UNKNOWN = new SurfaceProperties(false, 0, 0, 0, 0);

    /** Vanilla default surface (stone-like): slipperiness 0.6, multipliers 1.0. */
    public static SurfaceProperties defaultSurface() {
        return new SurfaceProperties(true, 0.6, 1.0, 1.0, 0.0);
    }

    public static SurfaceProperties of(double slipperiness) {
        return new SurfaceProperties(true, slipperiness, 1.0, 1.0, 0.0);
    }
}
