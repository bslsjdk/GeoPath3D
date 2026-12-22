package io.geopath3d.runtime;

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

    private MinecraftPlayerProfiles() {}

    /** Standing player ground profile. */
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

    /** Profile from a real captured player state; rejects unsupported motion environments. */
    public static MovementProfile fromState(PlayerState state) {
        if (state == null) throw new IllegalArgumentException("player state required");
        if (!state.groundNavigationEligible())
            throw new IllegalArgumentException("player state is not eligible for ground navigation: "
                    + "onGround=" + state.onGround() + " inWater=" + state.inWater()
                    + " inLava=" + state.inLava() + " flying=" + state.flying()
                    + " swimming=" + state.swimming() + " passenger=" + state.passenger());
        return MovementProfile.builder("minecraft_player",
                        new BoxShape(AABB.of(-state.width() / 2, 0, -state.width() / 2,
                                state.width() / 2, state.height(), state.width() / 2)))
                .maxHorizontalStep(0.5).maxUpStep(0.6).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05).build();
    }
}
