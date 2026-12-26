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
     * PHASE-22: abstraction over the client's auto-jump option so the restore lifecycle can be
     * unit-tested without a running Minecraft client. The default implementation reads/writes
     * MinecraftClient.options.getAutoJump(); tests inject a fake store.
     */
    interface AutoJumpStore {
        Boolean get();
        void set(boolean value);
    }

    private static volatile AutoJumpStore autoJumpStore = new AutoJumpStore() {
        @Override public Boolean get() {
            MinecraftClient client = MinecraftClient.getInstance();
            return client == null || client.options == null ? null : client.options.getAutoJump().getValue();
        }
        @Override public void set(boolean value) {
            MinecraftClient client = MinecraftClient.getInstance();
            if (client == null || client.options == null) throw new IllegalStateException("client options unavailable");
            client.options.getAutoJump().setValue(value);
        }
    };

    static void setAutoJumpStore(AutoJumpStore store) { autoJumpStore = store; }
    static AutoJumpStore autoJumpStore() { return autoJumpStore; }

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
        /** PHASE-22: the exact values consumed by this tick's movement (for calibration records). */
        float usedForward, usedSideways;
        boolean usedJumping;
        @Override public void tick(boolean slowDown, float factor) {
            float f = io.geopath3d.runtime.InputShaping.shape(baseForward, slowDown, factor);
            float s = io.geopath3d.runtime.InputShaping.shape(baseSideways, slowDown, factor);
            usedForward = f; usedSideways = s; usedJumping = baseJumping;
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
    private String autoJumpRestoreDiagnostic;
    private int autoJumpRestoreFailures;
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
        // PHASE-36: start the view baseline from the player's REAL view instead of NaN. A NaN
        // baseline made InputShaping.isManualViewChange() return false until the first setYaw,
        // so a mouse turn before the first steering tick was never reported as manual takeover.
        appliedYaw = player.getYaw();
        appliedPitch = player.getPitch();
        // PHASE-21: the vanilla auto-jump sets input.jumping from ticksToNextAutojump inside
        // tickMovement. During controlled action execution it would press jump on its own, so
        // the option is switched off for the duration of the control and restored on release.
        captureAutoJump();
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
        double f = Double.isFinite(forward) ? Math.max(-1, Math.min(1, forward)) : 0;
        double s = Double.isFinite(sideways) ? Math.max(-1, Math.min(1, sideways)) : 0;
        injected.baseForward = (float) f;
        injected.baseSideways = (float) s;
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

    /** PHASE-22: captures the original auto-jump value and disables it during control. */
    void captureAutoJump() {
        if (savedAutoJump != null) {
            // PHASE-36: a previous restore failed and its saved original value is still pending.
            // Retry it first; never overwrite it with the forced-off value currently in the store
            // (that silently turned an original `true` into `false`).
            restoreAutoJump();
            if (savedAutoJump != null) {
                try {
                    autoJumpStore.set(false);
                } catch (RuntimeException e) {
                    autoJumpRestoreDiagnostic = "autoJump could not be disabled while restore is pending: "
                            + e.getClass().getSimpleName() + ": " + e.getMessage();
                }
                return;
            }
        }
        try {
            savedAutoJump = autoJumpStore.get();
            if (savedAutoJump == null) {
                // cannot read the original setting: record it instead of pretending it was restored
                autoJumpRestoreDiagnostic = "autoJump original value could not be captured (client/options unavailable)";
            } else if (savedAutoJump) {
                autoJumpStore.set(false);
            }
        } catch (RuntimeException e) {
            savedAutoJump = null;
            autoJumpRestoreDiagnostic = "autoJump original value could not be captured: "
                    + e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    /** Stops control: restores the real input and releases all movement keys. */
    public void release() {
        if (!active && savedAutoJump == null) return;
        try {
            clearFields();
            if (bound != null && bound.input == injected && original != null) bound.input = original;
        } finally {
            active = false;
            bound = null;
            original = null;
            manualTakeover = false;
            restoreAutoJump();
        }
    }

    /**
     * PHASE-22: restores the original auto-jump setting on every exit path. When the setting
     * cannot be written the saved value is kept and a concrete diagnostic is recorded (never a
     * silent loss). Idempotent: a second call after a successful restore does nothing.
     */
    void restoreAutoJump() {
        if (savedAutoJump == null) return;
        try {
            autoJumpStore.set(savedAutoJump);
            Boolean actual = autoJumpStore.get();
            if (!Boolean.valueOf(savedAutoJump).equals(actual)) {
                autoJumpRestoreFailures++;
                autoJumpRestoreDiagnostic = "autoJump restore mismatch: saved=" + savedAutoJump + " actual=" + actual;
                return;
            }
            savedAutoJump = null;
            autoJumpRestoreDiagnostic = null;
        } catch (RuntimeException e) {
            autoJumpRestoreFailures++;
            autoJumpRestoreDiagnostic = "autoJump restore failed: " + e.getClass().getSimpleName() + ": "
                    + e.getMessage() + ", saved=" + savedAutoJump;
        }
    }

    /** PHASE-22: last auto-jump restore diagnostic, null when restored cleanly. */
    public String autoJumpRestoreDiagnostic() { return autoJumpRestoreDiagnostic; }
    public int autoJumpRestoreFailures() { return autoJumpRestoreFailures; }
    public Boolean savedAutoJump() { return savedAutoJump; }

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
        injected.usedForward = 0;
        injected.usedSideways = 0;
        injected.usedJumping = false;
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
        if (client == null || client.options == null) return manualTakeover;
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
        if (player == null || !Float.isFinite(yawDegrees)) return;
        player.setYaw(yawDegrees);
        appliedYaw = player.getYaw();
        appliedPitch = player.getPitch();
    }

    /** PHASE-22: the forward/sideways/jump values actually consumed by the last movement tick. */
    public double[] lastUsed() {
        return new double[]{injected.usedForward, injected.usedSideways, injected.usedJumping ? 1 : 0};
    }

    /** Real player velocity, client thread. */
    public static double[] velocity(ClientPlayerEntity player) {
        return new double[]{player.getVelocity().x, player.getVelocity().y, player.getVelocity().z};
    }
}
