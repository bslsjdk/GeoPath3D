package io.geopath3d.runtime;

/**
 * PHASE-23: concrete runtime recovery failure reasons. Failures are never collapsed into a
 * generic NO_PATH.
 */
public enum ReplanFailureReason {
    WORLD_VERSION_UNRELIABLE,
    CHANGE_HISTORY_INCOMPLETE,
    UNKNOWN_SURFACE_PROPERTIES,
    PLAYER_STATE_UNSTABLE,
    NO_SAFE_BRAKING_ROUTE,
    AIRBORNE_RECOVERY_UNSAFE,
    SNAPSHOT_CHANGED_DURING_PLANNING,
    PLAN_INVALID_AFTER_REVALIDATION,
    MANUAL_TAKEOVER,
    REPLAN_RETRY_EXHAUSTED,
    // PHASE-24: explicit chunk lifecycle failure reasons (old values preserved for compatibility)
    CHUNK_UNLOADED,
    CHUNK_RELOADING,
    CHUNK_DATA_INCOMPLETE,
    CHUNK_READY,
    CHUNK_VERSION_UNRELIABLE,
    RECOVERY_RETRY_EXHAUSTED
}
