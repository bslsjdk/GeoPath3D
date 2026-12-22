package io.geopath3d.fabric.client;

/**
 * PHASE-19: visual perception mode is an optional, independent module. Navigation never requires
 * it. The default is OFF.
 */
public final class VisualModeState {
    public enum Mode { OFF, ON_DEMAND, CONTINUOUS }
    private static volatile Mode mode = Mode.OFF;
    private VisualModeState() {}
    public static Mode mode() { return mode; }
    public static void set(Mode m) { mode = m == null ? Mode.OFF : m; }
}
