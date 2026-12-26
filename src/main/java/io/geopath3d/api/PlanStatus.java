package io.geopath3d.api;

/** Unified plan outcome exposed to the mc-ai adapter (contract §13). */
public enum PlanStatus {
    SUCCESS,
    PARTIAL,
    NO_PATH,
    UNREACHABLE,
    START_BLOCKED,
    GOAL_BLOCKED,
    UNSUPPORTED,
    STALE,
    BUDGET_EXCEEDED,
    CANCELLED,
    INVALID_INPUT,
    INTERNAL_ERROR
}
