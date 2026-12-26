package io.geopath3d.program;

import io.geopath3d.math.Vector3;

/**
 * Pure evaluator for {@link Condition} over a {@link ProgramState}. Unknown data evaluates to
 * false; no game state is read directly.
 */
public final class ConditionEvaluator {
    private ConditionEvaluator() {}

    public static boolean evaluate(Condition condition, ProgramState state) {
        if (condition == null || state == null)
            throw new IllegalArgumentException("condition and state required");
        return switch (condition) {
            case Condition.PositionInRegion c -> c.region().contains(state.playerPosition());
            case Condition.DistanceTo c -> state.playerPosition().distance(c.point()) <= c.maxDistance() + 1e-9;
            case Condition.OnGround c -> state.onGround();
            case Condition.VelocityBelow c -> state.velocity().length() <= c.maxSpeed() + 1e-9;
            case Condition.BlockAt c -> c.expectedDescriptor().equals(state.blocks().get(c.pos()));
            case Condition.EntityNear c -> {
                Vector3 pos = state.entityPositions().get(c.entityId());
                yield pos != null && pos.distance(state.playerPosition()) <= c.maxDistance() + 1e-9;
            }
            case Condition.TickAtLeast c -> state.tick() >= c.tick();
            case Condition.IterationAtLeast c -> state.iterationCount() >= c.count();
            case Condition.VariableEquals c -> c.value().equals(state.variables().get(c.name()));
            case Condition.And c -> {
                for (Condition term : c.terms()) if (!evaluate(term, state)) yield false;
                yield true;
            }
            case Condition.Or c -> {
                for (Condition term : c.terms()) if (evaluate(term, state)) yield true;
                yield false;
            }
            case Condition.Not c -> !evaluate(c.term(), state);
        };
    }
}
