package io.geopath3d.action;

import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;

import java.util.Map;

/**
 * PHASE-21: one macro action with a fully determined start and terminal state.
 *
 * A macro action begins on a valid support surface at rest (grounded, zero velocity) and ends
 * the same way. That is what makes a position-only search sound for the macro graph: every edge
 * starts and ends in the same state, so the same position can never be reached with two
 * different successor sets. In-flight states are internal to the trajectory and are never search
 * nodes. The trajectory is the exact per-tick discrete simulation that was validated.
 */
public record Action(ActionKind kind, Vector3 start, Vector3 end, int ticks,
                     Vector3 initialVelocity, Vector3 terminalVelocity,
                     MotionState startState, MotionState endState,
                     ActionTrajectory trajectory, Map<String, String> params, double cost) {
    public Action {
        if (kind == null || start == null || end == null || trajectory == null)
            throw new IllegalArgumentException("kind, start, end and trajectory required");
        if (ticks <= 0) throw new IllegalArgumentException("ticks must be > 0");
        if (initialVelocity == null) initialVelocity = Vector3.ZERO;
        if (terminalVelocity == null) terminalVelocity = Vector3.ZERO;
        if (startState == null) startState = MotionState.GROUNDED;
        if (endState == null) endState = MotionState.GROUNDED;
        if (params == null) params = Map.of();
        else params = Map.copyOf(params);
        if (!Double.isFinite(cost) || cost < 0) throw new IllegalArgumentException("cost must be finite and >= 0");
    }

    /** True when the macro begins and ends grounded at rest (the only form the macro graph uses). */
    public boolean isMacroBoundary() {
        return startState == MotionState.GROUNDED && endState == MotionState.GROUNDED
                && initialVelocity.length() < 1e-6 && terminalVelocity.length() < 1e-6;
    }
}
