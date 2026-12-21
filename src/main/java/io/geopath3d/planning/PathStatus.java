package io.geopath3d.planning;

/** Unified planner outcome. NO_PATH means search exhausted and no path exists; PARTIAL means a validated path exists but search did not complete its optimality proof. */
public enum PathStatus {
    SUCCESS,
    /** Search interrupted (budget/cancel) but a fully validated path was found; optimality not proven. */
    PARTIAL,
    NO_PATH,
    START_BLOCKED,
    GOAL_BLOCKED,
    INVALID_INPUT,
    CANCELLED,
    BUDGET_EXCEEDED,
    INTERNAL_ERROR
}
