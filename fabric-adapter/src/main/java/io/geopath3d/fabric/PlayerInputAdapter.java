package io.geopath3d.fabric;

import net.minecraft.client.MinecraftClient;
import net.minecraft.client.input.Input;
import net.minecraft.client.network.ClientPlayerEntity;

/**
 * PHASE-19: Fabric input adapter for ground auto-navigation.
 *
 * It does NOT teleport or modify the player's coordinates and does NOT bypass Minecraft's own
 * movement/collision code. It replaces {@code player.input} with an {@link Input} whose
 * {@code tick()} is a no-op (so the keyboard's per-tick refresh does not overwrite our values),
 * sets the same movement fields the keyboard would set, and lets the vanilla
 * {@code ClientPlayerEntity.tickMovement()} move the player through normal physics.
 *
 * All methods must run on the client thread. When released, the original keyboard input object
 * is restored and all movement fields are zeroed, so the player stops immediately.
 *
 * Supported: forward, back, left, right, release. Not supported (explicitly rejected elsewhere):
 * jump, sprint, sneak, swim, fly, climb, vehicles.
 */
public final class PlayerInputAdapter {
    /**
     * Injected input: replaces the keyboard refresh but reproduces its per-tick semantics.
     * The controller sets base values; every tick (including vanilla's SlowDown, e.g. using an
     * item) the fields are RECOMPUTED from those bases instead of scaling the previous tick's
     * value, so continuous SlowDown does not compound/exponentially decay.
     */
    private static final class InjectedInput extends Input {
        float baseForward, baseSideways;
        /** PHASE-21: true only in the controller's jump window tick (single tick, never held). */
        boolean baseJumping;
        @Override public void tick(boolean slowDown, float factor) {
            float f = io.geopath3d.runtime.InputShaping.shape(baseForward, slowDown, factor);
            float s = io.geopath3d.runtime.InputShaping.shape(baseSideways, slowDown, factor);
            movementForward = f;
            movementSideways = s;
            pressingForward = baseForward > 0;
            pressingBack = baseForward < 0;
            pressingLeft = baseSideways > 0;
            pressingRight = baseSideways < 0;
            jumping = baseJumping;
            sneaking = false;
            // a jump press is consumed by this tick; holding it would re-jump after the cooldown
            baseJumping = false;
        }
    }

    private final InjectedInput injected = new InjectedInput();
    private Input original;
    private ClientPlayerEntity bound;
    private boolean active;
    private boolean manualTakeover;
    private Boolean savedAutoJump;
    private float appliedYaw = Float.NaN, appliedPitch = Float.NaN;
    private static final float VIEW_TAKEOVER_TOLERANCE_DEGREES = 3f;

    /** Begins control: swaps in the injected input, remembering the real keyboard input. */
    public void begin(ClientPlayerEntity player) {
        if (player == null) throw new IllegalArgumentException("player required");
        if (active && bound == player) return;
        if (active) release();
        bound = player;
        original = player.input;
        player.input = injected;
        active = true;
        manualTakeover = false;
        appliedYaw = Float.NaN; appliedPitch = Float.NaN;
        // PHASE-21: the vanilla auto-jump sets input.jumping from ticksToNextAutojump inside
        // tickMovement. During controlled action execution it would press jump on its own, so
        // the option is switched off for the duration of the control and restored on release.
        MinecraftClient client = MinecraftClient.getInstance();
        if (client != null && client.options != null) {
            savedAutoJump = client.options.getAutoJump().getValue();
            if (Boolean.TRUE.equals(savedAutoJump)) client.options.getAutoJump().setValue(false);
        }
        clearFields();
    }

    /** Applies movement intent for this tick (values in [-1,1], same semantics as keyboard). */
    public void apply(double forward, double sideways) {
        apply(forward, sideways, false);
    }

    /**
     * PHASE-21: applies movement intent plus a controlled jump press. {@code jump=true} is only
     * passed for the single jump-window tick; the injected input consumes it on its next tick so
     * a held key can never re-jump after the vanilla 10-tick cooldown.
     */
    public void apply(double forward, double sideways, boolean jump) {
        if (!active) return;
        injected.baseForward = (float) Math.max(-1, Math.min(1, forward));
        injected.baseSideways = (float) Math.max(-1, Math.min(1, sideways));
        injected.baseJumping = jump;
        // Apply immediately for this tick as well; the vanilla input tick recomputes from the
        // same base values with the SlowDown factor.
        injected.movementForward = injected.baseForward;
        injected.movementSideways = injected.baseSideways;
        injected.pressingForward = injected.baseForward > 0;
        injected.pressingBack = injected.baseForward < 0;
        injected.pressingLeft = injected.baseSideways > 0;
        injected.pressingRight = injected.baseSideways < 0;
        injected.jumping = jump;
        injected.sneaking = false;
    }

    /** Stops control: restores the real input and releases all movement keys. */
    public void release() {
        if (!active) return;
        try {
            clearFields();
            if (bound != null && bound.input == injected && original != null) bound.input = original;
        } finally {
            active = false;
            bound = null;
            original = null;
            if (savedAutoJump != null) {
                MinecraftClient client = MinecraftClient.getInstance();
                if (client != null && client.options != null)
                    client.options.getAutoJump().setValue(savedAutoJump);
                savedAutoJump = null;
            }
        }
    }

    private void clearFields() {
        injected.baseForward = 0;
        injected.baseSideways = 0;
        injected.movementForward = 0;
        injected.movementSideways = 0;
        injected.pressingForward = false;
        injected.pressingBack = false;
        injected.pressingLeft = false;
        injected.pressingRight = false;
        injected.jumping = false;
        injected.baseJumping = false;
        injected.sneaking = false;
    }

    public boolean isActive() { return active; }
    public boolean manualTakeover() { return manualTakeover; }
    public void clearManualTakeover() { manualTakeover = false; }

    /**
     * Detects manual takeover while auto control is active: the user pressed any real movement
     * key (W/A/S/D), jump or sneak. The controller must then stop and release input immediately.
     */
    public boolean pollManualTakeover() {
        if (!active) return false;
        MinecraftClient client = MinecraftClient.getInstance();
        if (client == null || client.options == null) return false;
        boolean pressed = client.options.forwardKey.isPressed()
                || client.options.backKey.isPressed()
                || client.options.leftKey.isPressed()
                || client.options.rightKey.isPressed()
                || client.options.jumpKey.isPressed()
                || client.options.sneakKey.isPressed();
        if (pressed) manualTakeover = true;
        if (bound != null && io.geopath3d.runtime.InputShaping.isManualViewChange(
                appliedYaw, appliedPitch, bound.getYaw(), bound.getPitch(),
                VIEW_TAKEOVER_TOLERANCE_DEGREES)) {
            manualTakeover = true;
        }
        return manualTakeover;
    }

    /**
     * Sets the player's yaw (normal mouse-look equivalent, not a position change).
     * PHASE-20: pitch is preserved — it is the player's own vertical look and auto-navigation
     * never needs to reset it. A view the player turns manually is reported as manual takeover
     * by {@link #pollManualTakeover()} before the next steering tick overwrites it.
     */
    public void setYaw(ClientPlayerEntity player, float yawDegrees) {
        if (player == null) return;
        player.setYaw(yawDegrees);
        appliedYaw = player.getYaw();
        appliedPitch = player.getPitch();
    }

    /** Real player velocity, client thread. */
    public static double[] velocity(ClientPlayerEntity player) {
        return new double[]{player.getVelocity().x, player.getVelocity().y, player.getVelocity().z};
    }
}
