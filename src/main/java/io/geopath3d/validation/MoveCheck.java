package io.geopath3d.validation;

import io.geopath3d.action.Action;

/**
 * Outcome of checking whether one straight movement between two reference positions is legal.
 *
 * PHASE-22: an action-model checker also reports the real {@link Action} it generated, so the
 * planner can use the action's true terminal state as the search node instead of the requested
 * grid target. The compatibility constructor keeps geometric checkers unchanged (action null).
 */
public record MoveCheck(boolean allowed, double cost, String reason, int collisionChecks, Action action) {
    public MoveCheck(boolean allowed, double cost, String reason, int collisionChecks) {
        this(allowed, cost, reason, collisionChecks, null);
    }

    public static MoveCheck allow(double cost, int checks) { return new MoveCheck(true, cost, null, checks, null); }
    public static MoveCheck allow(double cost, int checks, Action action) {
        return new MoveCheck(true, cost, null, checks, action);
    }
    public static MoveCheck reject(String reason, int checks) { return new MoveCheck(false, Double.POSITIVE_INFINITY, reason, checks, null); }
}
