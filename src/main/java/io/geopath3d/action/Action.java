package io.geopath3d.action;

import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;

import java.util.Map;

/**
 * PHASE-21/22: one macro action with a fully determined start and terminal state.
 *
 * A macro action begins on a valid support surface at rest (grounded, horizontal velocity
 * clamped to zero) and ends the same way. That is what makes a position-only search sound for
 * the macro graph: every edge starts and ends in the same state, so the same position can never
 * be reached with two different successor sets. In-flight states are internal to the trajectory
 * and are never search nodes. The trajectory is the exact per-tick discrete simulation that was
 * validated, including the per-tick control input that produced it.
 *
 * PHASE-22 contract: {@code initialVelocity} must equal the first trajectory sample velocity
 * and {@code terminalVelocity} the last one. A resting endpoint keeps the vertical residual
 * {@code -gravity*verticalDrag} (vanilla -0.0784 after Block.onEntityLand zeroes vy and the
 * travel gravity step re-applies it); horizontal components are exactly zero after the 0.003
 * clamp. The verifier enforces the residual against the profile's motion parameters.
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
        if (startState != MotionState.GROUNDED || endState != MotionState.GROUNDED) return false;
        ActionTrajectory.Sample first = trajectory.start();
        ActionTrajectory.Sample last = trajectory.end();
        if (!first.position().equals(start) || !last.position().equals(end)) return false;
        if (!first.onGround() || !last.onGround()) return false;
        if (!sameVelocity(initialVelocity, first.velocity())) return false;
        if (!sameVelocity(terminalVelocity, last.velocity())) return false;
        return horizontalZero(initialVelocity) && horizontalZero(terminalVelocity)
                && initialVelocity.y() <= 1e-9 && terminalVelocity.y() <= 1e-9;
    }

    private static boolean sameVelocity(Vector3 a, Vector3 b) {
        return Math.abs(a.x() - b.x()) <= 1e-9 && Math.abs(a.y() - b.y()) <= 1e-9
                && Math.abs(a.z() - b.z()) <= 1e-9;
    }

    private static boolean horizontalZero(Vector3 v) {
        return Math.abs(v.x()) <= 1e-9 && Math.abs(v.z()) <= 1e-9;
    }
}
