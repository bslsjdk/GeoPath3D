package io.geopath3d.runtime;

import io.geopath3d.api.MovementMode;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.movement.MovementProfile;

/**
 * Real Minecraft player MovementProfile. Player box is 0.6 x 1.8 (standing), origin at the feet:
 * local box x,z ∈ [-0.3,0.3], y ∈ [0,1.8]. This phase supports only ground walking (flat ground,
 * small height difference, legal falls, ground support, static obstacle avoidance). Jump, swim,
 * fly and complex dynamic motion are NOT supported and are not marked as supported.
 */
public final class MinecraftPlayerProfiles {
    public static final double WIDTH = 0.6;
    public static final double HEIGHT = 1.8;
    /** PHASE-40: crouched (sneaking) player hitbox height, vanilla 1.5. */
    public static final double SNEAK_HEIGHT = 1.5;

    private MinecraftPlayerProfiles() {}

    /** Standing player ground profile (no motion parameters: earlier straight-line behaviour). */
    public static MovementProfile standing() {
        return MovementProfile.builder("minecraft_player",
                        new BoxShape(AABB.of(-WIDTH / 2, 0, -WIDTH / 2, WIDTH / 2, HEIGHT, WIDTH / 2)))
                .maxHorizontalStep(0.5)
                .maxUpStep(0.6)      // vanilla step height (no jump)
                .maxDownStep(3.0)    // legal falls
                .requiresGroundSupport(true)
                .groundSupportProbe(0.05)
                .build();
    }

    /**
     * PHASE-21: standing profile with per-tick motion parameters supplied by the caller (the
     * Fabric adapter reads the real attributes/slipperiness from the live player and world).
     */
    public static MovementProfile standing(io.geopath3d.action.MotionParameters motion) {
        if (motion == null) return standing();
        return MovementProfile.builder("minecraft_player",
                        new BoxShape(AABB.of(-WIDTH / 2, 0, -WIDTH / 2, WIDTH / 2, HEIGHT, WIDTH / 2)))
                .maxHorizontalStep(0.5)
                .maxUpStep(motion.stepHeight())
                .maxDownStep(3.0)
                .requiresGroundSupport(true)
                .groundSupportProbe(0.05)
                .motion(motion)
                .build();
    }

    /** Profile from a real captured player state; rejects unsupported motion environments. */
    public static MovementProfile fromState(PlayerState state) {
        return fromState(state, null);
    }

    /**
     * PHASE-21: profile from a real player state with caller-supplied motion parameters.
     * When motion is null the profile keeps the earlier straight-line behaviour.
     */
    public static MovementProfile fromState(PlayerState state, io.geopath3d.action.MotionParameters motion) {
        return fromState(state, motion, null, false);
    }

    /**
     * PHASE-22: profile with caller-supplied position-dependent environment parameters. When
     * {@code environmentQuery} is non-null the dynamics read slipperiness/multipliers per tick
     * from it and an unknown material rejects the action instead of using a single friction.
     */
    public static MovementProfile fromState(PlayerState state, io.geopath3d.action.MotionParameters motion,
                                            io.geopath3d.action.EnvironmentMotionQuery environmentQuery,
                                            boolean requireEnvironmentParameters) {
        return fromStateForMode(state, motion, environmentQuery, requireEnvironmentParameters, MovementMode.WALK);
    }

    /**
     * PHASE-40: profile for a movement mode. SNEAK uses the crouched player height 1.5 (vanilla
     * crouching hitbox); other modes use the captured player height. The shape is used for
     * collision, standability, support and verification of the generated sneak actions.
     */
    public static MovementProfile fromStateForMode(PlayerState state, io.geopath3d.action.MotionParameters motion,
                                                   io.geopath3d.action.EnvironmentMotionQuery environmentQuery,
                                                   boolean requireEnvironmentParameters, MovementMode mode) {
        if (state == null) throw new IllegalArgumentException("player state required");
        if (mode == null) throw new IllegalArgumentException("movement mode required");
        if (!state.groundNavigationEligible())
            throw new IllegalArgumentException("player state is not eligible for ground navigation: "
                    + "onGround=" + state.onGround() + " inWater=" + state.inWater()
                    + " inLava=" + state.inLava() + " flying=" + state.flying()
                    + " swimming=" + state.swimming() + " passenger=" + state.passenger());
        double height = mode == MovementMode.SNEAK ? SNEAK_HEIGHT : state.height();
        MovementProfile.Builder b = MovementProfile.builder("minecraft_player",
                        new BoxShape(AABB.of(-state.width() / 2, 0, -state.width() / 2,
                                state.width() / 2, height, state.width() / 2)))
                .maxHorizontalStep(0.5).maxUpStep(motion == null ? 0.6 : motion.stepHeight()).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05);
        if (motion != null) b.motion(motion);
        if (environmentQuery != null) b.environmentQuery(environmentQuery);
        b.requireEnvironmentParameters(requireEnvironmentParameters);
        return b.build();
    }
}
