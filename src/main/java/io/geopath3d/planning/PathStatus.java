package io.geopath3d.planning;

/** Unified planner outcome. NO_PATH means search exhausted or blocked by space/budget-independent limits. */
public enum PathStatus {
    SUCCESS,
    NO_PATH,
    START_BLOCKED,
    GOAL_BLOCKED,
    INVALID_INPUT,
    CANCELLED,
    BUDGET_EXCEEDED,
    INTERNAL_ERROR
}
