package io.geopath3d.runtime;

/**
 * PHASE-23: bounded replanning retries with a coalescing window. Rapid consecutive world
 * changes are merged instead of starting a plan on every tick, and the total attempts are
 * bounded; exhaustion is an explicit REPLAN_RETRY_EXHAUSTED failure.
 */
public final class ReplanRetryPolicy {
    private final int maxAttempts;
    private final int coalesceTicks;
    private int attempts;
    private long lastAttemptTick = Long.MIN_VALUE;
    private long pendingTick = Long.MIN_VALUE;
    private long pendingWorldVersion = Long.MIN_VALUE;

    public ReplanRetryPolicy(int maxAttempts, int coalesceTicks) {
        if (maxAttempts < 1) throw new IllegalArgumentException("maxAttempts must be >= 1");
        if (coalesceTicks < 0) throw new IllegalArgumentException("coalesceTicks must be >= 0");
        this.maxAttempts = maxAttempts;
        this.coalesceTicks = coalesceTicks;
    }

    /** Resets counters for a brand-new execution (not a recovery retry). */
    public void reset() {
        attempts = 0;
        lastAttemptTick = Long.MIN_VALUE;
        pendingTick = Long.MIN_VALUE;
        pendingWorldVersion = Long.MIN_VALUE;
    }

    public int attempts() { return attempts; }
    public int maxAttempts() { return maxAttempts; }
    public boolean exhausted() { return attempts >= maxAttempts; }

    /** Records an invalidation event; repeated events inside the window merge. */
    public void onInvalidation(long tick, long worldVersion) {
        if (pendingTick == Long.MIN_VALUE) {
            pendingTick = tick;
            pendingWorldVersion = worldVersion;
        }
    }

    public boolean pending() { return pendingTick != Long.MIN_VALUE; }
    public long pendingWorldVersion() { return pendingWorldVersion; }

    /** True when an attempt may start now (coalescing window elapsed, attempts left). */
    public boolean ready(long tick) {
        if (pendingTick == Long.MIN_VALUE || exhausted()) return false;
        if (lastAttemptTick != Long.MIN_VALUE && tick - lastAttemptTick < coalesceTicks) return false;
        return tick - pendingTick >= coalesceTicks;
    }

    public void attemptStarted(long tick) {
        attempts++;
        lastAttemptTick = tick;
        pendingTick = Long.MIN_VALUE;
        pendingWorldVersion = Long.MIN_VALUE;
    }
}
