package io.geopath3d.action;

/**
 * PHASE-22: switch for the action-model cost optimizations so the benchmark can measure the
 * same scenarios before/after within one harness. Default = optimized. The switch only affects
 * the candidate pre-filter and the failed-edge cache; safety verification is identical in both
 * modes (every accepted action is still generated and independently verified).
 */
public final class ActionOptimization {
    private static volatile boolean baseline = false;

    private ActionOptimization() {}

    public static boolean baseline() { return baseline; }
    public static void setBaseline(boolean v) { baseline = v; }

    /** True when the target-support candidate pre-filter is active. */
    public static boolean candidateFilterEnabled() { return !baseline; }
    /** True when failed edge results are cached for the request lifetime. */
    public static boolean failureCacheEnabled() { return !baseline; }
}
