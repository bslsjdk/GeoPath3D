package io.geopath3d.runtime;

/**
 * PHASE-23: strict recovery state machine. Every transition must be allowed by the table;
 * illegal transitions are rejected and leave the state unchanged.
 */
public final class ReplanStateMachine {
    private RecoveryState state = RecoveryState.RUNNING;
    private ReplanFailureReason failure;
    private String detail = "";

    public RecoveryState state() { return state; }
    public ReplanFailureReason failure() { return failure; }
    public String detail() { return detail; }

    /**
     * Applies one transition. Allowed edges:
     *  RUNNING -> INVALIDATED
     *  INVALIDATED -> BRAKING / AIRBORNE_RECOVERY / SNAPSHOT_REFRESH / FAILED
     *  BRAKING -> SNAPSHOT_REFRESH / FAILED
     *  AIRBORNE_RECOVERY -> SNAPSHOT_REFRESH / RUNNING / FAILED
     *  SNAPSHOT_REFRESH -> PLANNING / FAILED / INVALIDATED
     *  PLANNING -> READY_TO_RESUME / REPLAN_FAILED / SNAPSHOT_REFRESH / INVALIDATED
     *  READY_TO_RESUME -> RUNNING / INVALIDATED / FAILED
     *  REPLAN_FAILED -> SNAPSHOT_REFRESH / FAILED
     *  FAILED -> (terminal until a new start)
     */
    public boolean transition(RecoveryState target) {
        if (target == null) return false;
        if (!allowed(state, target)) return false;
        state = target;
        return true;
    }

    private static boolean allowed(RecoveryState from, RecoveryState to) {
        return switch (from) {
            case RUNNING -> to == RecoveryState.INVALIDATED;
            case INVALIDATED -> to == RecoveryState.BRAKING || to == RecoveryState.AIRBORNE_RECOVERY
                    || to == RecoveryState.SNAPSHOT_REFRESH || to == RecoveryState.FAILED;
            case BRAKING -> to == RecoveryState.SNAPSHOT_REFRESH || to == RecoveryState.FAILED
                    || to == RecoveryState.INVALIDATED; // PHASE-25: secondary invalidation
            case AIRBORNE_RECOVERY -> to == RecoveryState.SNAPSHOT_REFRESH
                    || to == RecoveryState.RUNNING || to == RecoveryState.FAILED
                    || to == RecoveryState.INVALIDATED; // PHASE-25: secondary invalidation
            case SNAPSHOT_REFRESH -> to == RecoveryState.PLANNING || to == RecoveryState.FAILED
                    || to == RecoveryState.INVALIDATED;
            case PLANNING -> to == RecoveryState.READY_TO_RESUME || to == RecoveryState.REPLAN_FAILED
                    || to == RecoveryState.SNAPSHOT_REFRESH || to == RecoveryState.INVALIDATED;
            case READY_TO_RESUME -> to == RecoveryState.RUNNING || to == RecoveryState.INVALIDATED
                    || to == RecoveryState.FAILED;
            case REPLAN_FAILED -> to == RecoveryState.SNAPSHOT_REFRESH || to == RecoveryState.FAILED;
            case FAILED -> false;
        };
    }

    /** Fails the recovery with a concrete reason; always allowed from any non-terminal state. */
    public boolean fail(ReplanFailureReason reason, String detail) {
        if (reason == null) return false;
        this.failure = reason;
        this.detail = detail == null ? "" : detail;
        state = RecoveryState.FAILED;
        return true;
    }

    /** Resets the machine to RUNNING for a brand-new execution (not a recovery). */
    public void reset() {
        state = RecoveryState.RUNNING;
        failure = null;
        detail = "";
    }
}
