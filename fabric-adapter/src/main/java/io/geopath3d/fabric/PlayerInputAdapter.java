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
    /** Injected input: ignores keyboard refresh; manual key presses are reported as takeover. */
    private static final class InjectedInput extends Input {
        @Override public void tick(boolean slowDown, float factor) {
            // keep movementForward/movementSideways exactly as set by the controller
            if (slowDown) {
                movementSideways *= factor;
                movementForward *= factor;
            }
        }
    }

    private final Input injected = new InjectedInput();
    private Input original;
    private ClientPlayerEntity bound;
    private boolean active;
    private boolean manualTakeover;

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
        clearFields();
    }

    /** Applies movement intent for this tick (values in [-1,1], same semantics as keyboard). */
    public void apply(double forward, double sideways) {
        if (!active) return;
        injected.movementForward = (float) Math.max(-1, Math.min(1, forward));
        injected.movementSideways = (float) Math.max(-1, Math.min(1, sideways));
        injected.pressingForward = injected.movementForward > 0;
        injected.pressingBack = injected.movementForward < 0;
        injected.pressingLeft = injected.movementSideways > 0;
        injected.pressingRight = injected.movementSideways < 0;
        injected.jumping = false;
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
        }
    }

    private void clearFields() {
        injected.movementForward = 0;
        injected.movementSideways = 0;
        injected.pressingForward = false;
        injected.pressingBack = false;
        injected.pressingLeft = false;
        injected.pressingRight = false;
        injected.jumping = false;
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
        return manualTakeover;
    }

    /** Sets the player's look direction (normal mouse-look equivalent, not a position change). */
    public void setYaw(ClientPlayerEntity player, float yawDegrees) {
        if (player == null) return;
        player.setYaw(yawDegrees);
        player.setPitch(0f);
    }

    /** Real player velocity, client thread. */
    public static double[] velocity(ClientPlayerEntity player) {
        return new double[]{player.getVelocity().x, player.getVelocity().y, player.getVelocity().z};
    }
}
