package io.geopath3d.runtime;

/**
 * PHASE-27: the single monotonic CLIENT tick clock shared by observations, planning, recovery
 * and execution. All absolute tick values on the planning/execution time axis come from here;
 * a per-execution counter that resets to 0 on start() would break the relationship
 *   t_actionStart = t_plannedStart + sum(d_i + w_i)
 * because observations and plan schedules are expressed in absolute ticks.
 */
public final class TickClock {
    private static final java.util.concurrent.atomic.AtomicLong TICK = new java.util.concurrent.atomic.AtomicLong(0);

    private TickClock() { }

    /** Advances the clock by one client tick; called once per END_CLIENT_TICK. */
    public static long advance() { return TICK.incrementAndGet(); }
    public static long current() { return TICK.get(); }
    /** Test hook: resets the clock (production never calls this). */
    public static void resetForTesting() { TICK.set(0); }
}
