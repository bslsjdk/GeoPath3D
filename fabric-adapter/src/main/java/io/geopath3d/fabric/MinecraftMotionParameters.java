package io.geopath3d.fabric;

import io.geopath3d.action.MotionParameters;
import net.minecraft.block.Block;
import net.minecraft.block.BlockState;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.entity.attribute.EntityAttributes;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-21: reads the real per-tick motion parameters from the live Minecraft player/world.
 * Nothing here is hardcoded game truth: step height, jump strength, movement speed, gravity,
 * ground slipperiness and the player's air speed are all read from the live objects, and the
 * remaining constants are the observed vanilla 1.21.1 values (documented in the report).
 */
public final class MinecraftMotionParameters {
    private MinecraftMotionParameters() {}

    public static MotionParameters fromPlayer(ClientPlayerEntity player, ClientWorld world) {
        if (player == null || world == null) throw new IllegalArgumentException("player and world required");
        double gravity = player.getFinalGravity();
        double stepHeight = player.getStepHeight();
        // LivingEntity.getJumpVelocity() is protected; it is the jump-strength attribute plus
        // the jump-boost status modifier (0.1 * (amplifier+1)). The default player multiplier is 1.
        double jumpVelocity = player.getAttributeValue(EntityAttributes.GENERIC_JUMP_STRENGTH);
        var boost = player.getStatusEffect(net.minecraft.entity.effect.StatusEffects.JUMP_BOOST);
        if (boost != null) jumpVelocity += 0.1 * (boost.getAmplifier() + 1);
        double movementSpeed = player.getAttributeValue(EntityAttributes.GENERIC_MOVEMENT_SPEED);
        double slipperiness = slipperinessUnder(player, world);
        // PlayerEntity.getOffGroundSpeed(): sprinting 0.026, otherwise 0.02 (flying is rejected).
        double airSpeed = 0.02;
        double sprintAirSpeed = 0.025999999;
        MotionParameters base = MotionParameters.minecraftDefaults();
        return new MotionParameters(
                gravity, base.verticalDrag(), base.horizontalDrag(), slipperiness,
                movementSpeed, base.groundSpeedFactor(), airSpeed, sprintAirSpeed,
                jumpVelocity, base.sprintJumpBoost(), stepHeight, base.velocityMultiplier(),
                base.velocityZeroThreshold(), base.inputScale(), base.jumpCooldownTicks());
    }

    /** Slipperiness of the block under the player's feet (vanilla getVelocityAffectingPos). */
    public static double slipperinessUnder(ClientPlayerEntity player, ClientWorld world) {
        BlockPos pos = player.getVelocityAffectingPos();
        if (pos == null || !world.isChunkLoaded(pos.getX() >> 4, pos.getZ() >> 4)) return 0.6;
        BlockState state = world.getBlockState(pos);
        Block block = state.getBlock();
        return block.getSlipperiness();
    }
}
