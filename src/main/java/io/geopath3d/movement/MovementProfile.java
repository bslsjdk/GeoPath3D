package io.geopath3d.movement;

import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Immutable description of a moving body and its constraints. The agent shape is expressed in
 * the agent's local frame; the reference point is the local origin.
 */
public final class MovementProfile {
    private final String name;
    private final Shape3D shape;
    private final Shape3D collisionShape;
    private final double maxHorizontalStep;
    private final double maxUpStep;
    private final double maxDownStep;
    private final boolean requiresGroundSupport;
    private final double maxSlopeRadians;
    private final double safetyClearance;
    private final double groundSupportProbe;
    private final boolean jumpApproximationAllowed;
    private final io.geopath3d.action.MotionParameters motion;
    private final io.geopath3d.action.EnvironmentMotionQuery environmentQuery;
    private final boolean requireEnvironmentParameters;

    private MovementProfile(Builder b) {
        this.name = b.name;
        this.shape = b.shape;
        this.maxHorizontalStep = b.maxHorizontalStep;
        this.maxUpStep = b.maxUpStep;
        this.maxDownStep = b.maxDownStep;
        this.requiresGroundSupport = b.requiresGroundSupport;
        this.maxSlopeRadians = b.maxSlopeRadians;
        this.safetyClearance = b.safetyClearance;
        this.groundSupportProbe = b.groundSupportProbe;
        this.jumpApproximationAllowed = b.jumpApproximationAllowed;
        this.motion = b.motion;
        this.environmentQuery = b.environmentQuery;
        this.requireEnvironmentParameters = b.requireEnvironmentParameters;
        this.collisionShape = b.safetyClearance > 0 ? inflate(b.shape, b.safetyClearance) : b.shape;
        if (b.shape == null) throw new IllegalArgumentException("shape required");
        if (b.maxHorizontalStep <= 0) throw new IllegalArgumentException("maxHorizontalStep must be > 0");
        if (b.maxUpStep < 0 || b.maxDownStep < 0) throw new IllegalArgumentException("vertical steps must be >= 0");
        if (b.maxSlopeRadians < 0 || b.maxSlopeRadians > Math.PI / 2) throw new IllegalArgumentException("maxSlope out of range");
        if (b.safetyClearance < 0) throw new IllegalArgumentException("safetyClearance must be >= 0");
        if (b.groundSupportProbe <= 0) throw new IllegalArgumentException("groundSupportProbe must be > 0");
    }

    private static Shape3D inflate(Shape3D shape, double clearance) {
        if (shape instanceof BoxShape b) return new BoxShape(b.box().expand(clearance));
        if (shape instanceof CompoundShape c) {
            List<Shape3D> children = new ArrayList<>();
            for (Shape3D s : c.children()) children.add(inflate(s, clearance));
            return new CompoundShape(children);
        }
        throw new IllegalArgumentException("safetyClearance inflation is only defined for box and compound-of-box shapes");
    }

    public static Builder builder(String name, Shape3D shape) { return new Builder(name, shape); }

    public String name() { return name; }
    /** Base shape without safety clearance. */
    public Shape3D shape() { return shape; }
    /** Shape used for collision checks (base shape inflated by safetyClearance). */
    public Shape3D collisionShape() { return collisionShape; }
    public double maxHorizontalStep() { return maxHorizontalStep; }
    public double maxUpStep() { return maxUpStep; }
    public double maxDownStep() { return maxDownStep; }
    public boolean requiresGroundSupport() { return requiresGroundSupport; }
    public double maxSlopeRadians() { return maxSlopeRadians; }
    public double safetyClearance() { return safetyClearance; }
    public double groundSupportProbe() { return groundSupportProbe; }
    public boolean jumpApproximationAllowed() { return jumpApproximationAllowed; }
    /**
     * PHASE-21: optional per-tick motion parameters for the unified action model. When null the
     * profile behaves exactly as in earlier phases (straight translation only, no dynamic jumps).
     */
    public io.geopath3d.action.MotionParameters motion() { return motion; }
    public boolean hasMotion() { return motion != null; }
    /**
     * PHASE-22: optional position-dependent environment parameters. Null means static mode: the
     * motion parameters' single slipperiness is used for the whole trajectory (legacy/tests).
     */
    public io.geopath3d.action.EnvironmentMotionQuery environmentQuery() { return environmentQuery; }
    /** True when the action model must query real per-position environment parameters. */
    public boolean requireEnvironmentParameters() { return requireEnvironmentParameters; }

    /** True if a straight translation by delta satisfies the profile's per-primitive constraints (ignoring collision). */
    public boolean allowsTranslation(Vector3 delta) {
        double horizontal = Math.hypot(delta.x(), delta.z());
        double vertical = delta.y();
        if (horizontal > maxHorizontalStep + 1e-12) return false;
        if (vertical > maxUpStep + 1e-12 || -vertical > maxDownStep + 1e-12) return false;
        if (horizontal > 1e-12 && maxSlopeRadians < Math.PI / 2 - 1e-12) {
            double slope = Math.atan2(Math.abs(vertical), horizontal);
            if (slope > maxSlopeRadians + 1e-12) return false;
        }
        return true;
    }

    public static final class Builder {
        private final String name;
        private final Shape3D shape;
        private double maxHorizontalStep = 1.0;
        private double maxUpStep = 0.0;
        private double maxDownStep = 0.0;
        private boolean requiresGroundSupport = false;
        private double maxSlopeRadians = Math.PI / 2;
        private double safetyClearance = 0.0;
        private double groundSupportProbe = 0.05;
        private boolean jumpApproximationAllowed = false;
        private io.geopath3d.action.MotionParameters motion;
        private io.geopath3d.action.EnvironmentMotionQuery environmentQuery;
        private boolean requireEnvironmentParameters;

        private Builder(String name, Shape3D shape) {
            if (name == null || name.isBlank()) throw new IllegalArgumentException("profile name required");
            this.name = name;
            this.shape = shape;
        }
        public Builder maxHorizontalStep(double v) { this.maxHorizontalStep = v; return this; }
        public Builder maxUpStep(double v) { this.maxUpStep = v; return this; }
        public Builder maxDownStep(double v) { this.maxDownStep = v; return this; }
        public Builder requiresGroundSupport(boolean v) { this.requiresGroundSupport = v; return this; }
        public Builder maxSlopeRadians(double v) { this.maxSlopeRadians = v; return this; }
        public Builder safetyClearance(double v) { this.safetyClearance = v; return this; }
        public Builder groundSupportProbe(double v) { this.groundSupportProbe = v; return this; }
        public Builder jumpApproximationAllowed(boolean v) { this.jumpApproximationAllowed = v; return this; }
        public Builder motion(io.geopath3d.action.MotionParameters v) { this.motion = v; return this; }
        public Builder environmentQuery(io.geopath3d.action.EnvironmentMotionQuery q) { this.environmentQuery = q; return this; }
        public Builder requireEnvironmentParameters(boolean v) { this.requireEnvironmentParameters = v; return this; }
        public MovementProfile build() { return new MovementProfile(this); }
    }
}
