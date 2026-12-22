package io.geopath3d.runtime;

/**
 * PHASE-20: Minecraft-free shaping rules for auto-navigation input.
 *
 * The injected input replaces the keyboard, so it must reproduce vanilla's per-tick semantics
 * instead of mutating the previous tick's scaled values:
 *  - {@code KeyboardInput.tick(slowDown, factor)} recomputes movement from the pressed keys
 *    every tick and only THEN multiplies by the slow factor. A slow factor applied to an
 *    already-scaled value compounds every tick (exponential decay); our input recomputes from
 *    the controller's base values every tick, so continuous SlowDown does not decay.
 *  - Turning only changes yaw. Pitch is the player's own vertical look and must be preserved.
 *  - A view direction changed by the player (mouse) relative to the yaw/pitch we last applied is
 *    a manual takeover signal, never silently overwritten.
 */
public final class InputShaping {
    private InputShaping() {}

    /** Movement for one tick from the controller base value and vanilla's SlowDown state. */
    public static float shape(float base, boolean slowDown, float factor) {
        if (!Float.isFinite(base)) return 0f;
        float clamped = Math.max(-1f, Math.min(1f, base));
        if (slowDown) {
            if (!Float.isFinite(factor) || factor < 0f || factor > 1f)
                throw new IllegalArgumentException("slow factor must be in [0,1]: " + factor);
            return clamped * factor;
        }
        return clamped;
    }

    /** Signed yaw difference in degrees normalized to (-180, 180]. */
    public static float yawDelta(float from, float to) {
        float d = (to - from) % 360f;
        if (d > 180f) d -= 360f;
        if (d <= -180f) d += 360f;
        return d;
    }

    /**
     * True when the live view differs from the direction auto-navigation last applied by more
     * than the tolerance: the player turned the view, so auto steering must stop instead of
     * fighting the mouse.
     */
    public static boolean isManualViewChange(float appliedYaw, float appliedPitch,
                                             float currentYaw, float currentPitch,
                                             float toleranceDegrees) {
        if (Float.isNaN(appliedYaw) || Float.isNaN(appliedPitch)) return false;
        if (Math.abs(yawDelta(appliedYaw, currentYaw)) > toleranceDegrees) return true;
        return Math.abs(currentPitch - appliedPitch) > toleranceDegrees;
    }
}
