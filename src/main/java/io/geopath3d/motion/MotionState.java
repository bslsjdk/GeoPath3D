package io.geopath3d.motion;

/**
 * Minimal motion state. JUMPING/FALLING are NOT separate states: they are derivable from
 * vertical velocity sign + GROUNDED/AIRBORNE (phase-4 conclusion). Keeping only two states
 * avoids redundant transition edges.
 */
public enum MotionState {
    GROUNDED,
    AIRBORNE;

    /** Derived motion phase for reporting; not a state machine state. */
    public enum Phase { STANDING, ASCENDING, DESCENDING, LANDING }
}
