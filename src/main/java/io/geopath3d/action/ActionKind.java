package io.geopath3d.action;

/**
 * PHASE-21 action semantics. These are geometric/physical kinds, independent of any game's
 * block types. A kind only becomes an executable capability when the movement profile supplies
 * the dynamics parameters and the action is validated against the real collision environment.
 */
public enum ActionKind {
    /** Ordinary ground movement: straight translation with ground support. */
    WALK,
    /** Step up within the profile's step height (auto-step in Minecraft). */
    STEP_UP,
    /** Step down within the profile's step-down limit; the descent is still simulated. */
    STEP_DOWN,
    /** Jump with an initial vertical velocity and an airborne flight phase. */
    JUMP,
    /** Free fall after leaving a support surface. */
    FALL,
    /** Landing transition onto a valid support surface (the last phase of a jump/fall). */
    LAND
}
