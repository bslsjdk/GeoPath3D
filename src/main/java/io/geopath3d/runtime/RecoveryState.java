package io.geopath3d.runtime;

/**
 * PHASE-23: explicit runtime recovery state machine states. A path that becomes invalid while
 * executing is never silently continued or replaced: it moves through these states with strict
 * conditions until execution is safely resumed or the recovery fails with a concrete reason.
 */
public enum RecoveryState {
    /** Executing the validated plan normally. */
    RUNNING,
    /** A valid invalidation event was observed; original input stopped, generation bumped. */
    INVALIDATED,
    /** Real player is on the ground but still moving: executing a validated braking trajectory. */
    BRAKING,
    /** Real player is airborne: verifying the remaining landing trajectory against the new world. */
    AIRBORNE_RECOVERY,
    /** Collecting a fresh consistent snapshot of the region needed for replanning. */
    SNAPSHOT_REFRESH,
    /** Planning on an immutable snapshot under a generation id. */
    PLANNING,
    /** Plan verified and revalidated; waiting for the client-thread commit checks. */
    READY_TO_RESUME,
    /** Replanning failed after bounded retries; input released, reason recorded. */
    REPLAN_FAILED,
    /** Unrecoverable failure (manual takeover, world switch, unsafe airborne state, ...). */
    FAILED
}
