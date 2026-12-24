package io.geopath3d.runtime;

import java.util.concurrent.atomic.AtomicLong;

/**
 * PHASE-25: monotonic revision of the DYNAMIC environment (entities), independent from the
 * static WorldChangeLog/RegionVersion. Bumped whenever entity observations or motion
 * predictions materially change (new/removed entity, position update beyond noise, capability
 * change, prediction window rollover). Planners and the runtime recovery envelope must gate on
 * BOTH static RegionVersion and this DynamicRevision (dual gate).
 */
public final class DynamicRevision {
    private static final AtomicLong GLOBAL = new AtomicLong(1);
    private final long value;

    public DynamicRevision(long value) { this.value = value; }

    public static long current() { return GLOBAL.get(); }
    public static long bump() { return GLOBAL.incrementAndGet(); }
    /** Test hook: never used by production. */
    public static void resetForTesting() { GLOBAL.set(1); }

    public long value() { return value; }
    public static boolean isCurrent(long observed) { return observed == GLOBAL.get(); }
    public static boolean isStale(long observed) { return observed < GLOBAL.get(); }

    @Override public String toString() { return "DynamicRevision{" + value + "}"; }
}
