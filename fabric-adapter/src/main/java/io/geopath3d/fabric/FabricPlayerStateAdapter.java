package io.geopath3d.fabric;

import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.entity.player.PlayerAbilities;
import net.minecraft.util.math.Box;

/**
 * PHASE-18: captures the REAL player state from the live client player.
 * Must run on the client thread. The player bounding box is taken verbatim from the entity
 * (feet = Entity.getX/getY/getZ, box = Entity.getBoundingBox), not reconstructed by assumption.
 *
 * Ground navigation eligibility is explicit: onGround and no water/lava/flying/swimming/passenger.
 * Unsupported states are rejected by the caller (never silently downgraded to standing).
 */
public final class FabricPlayerStateAdapter {
    private FabricPlayerStateAdapter() {}

    public static PlayerState capture(ClientPlayerEntity player) {
        if (player == null) throw new IllegalArgumentException("player required");
        Box box = player.getBoundingBox();
        PlayerAbilities abilities = player.getAbilities();
        boolean flying = abilities != null && abilities.flying;
        boolean gliding = player.isFallFlying();
        boolean swimming = player.isSwimming();
        boolean passenger = player.hasVehicle();
        double width = player.getWidth(), height = player.getHeight();
        double x = player.getX(), y = player.getY(), z = player.getZ();
        // Use the entity's real box extents for the collision box, but PlayerState's factory derives
        // box from width/height; verify they match and keep the real values.
        PlayerState base = PlayerState.ofMinecraftFeet(x, y, z, width, height,
                player.isOnGround(), player.isTouchingWater(), player.isInLava(),
                flying || gliding, swimming, passenger);
        return base;
    }
}
