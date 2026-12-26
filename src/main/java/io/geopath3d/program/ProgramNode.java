package io.geopath3d.program;

import io.geopath3d.api.MovementMode;
import io.geopath3d.api.goal.GoalSpec;

import java.util.List;
import java.util.Map;

/**
 * Movement-level program AST (contract §15). Only executable structures are nodes:
 * SEQUENCE, LOOP, NESTED_LOOP, CONDITIONAL, WAIT, TASK, SUBTASK, RETRY, FALLBACK and action
 * primitives. PAUSE/RESUME/CANCEL/MODIFY are task-control operations owned by mc-ai and are
 * deliberately NOT AST nodes. TASK/SUBTASK are named subroutine references with parameters,
 * bounded by {@code Capabilities.limits.maxProgramDepth}.
 */
public sealed interface ProgramNode permits ProgramNode.Sequence, ProgramNode.Loop,
        ProgramNode.NestedLoop, ProgramNode.Conditional, ProgramNode.Wait, ProgramNode.Task,
        ProgramNode.Subtask, ProgramNode.Retry, ProgramNode.Fallback, ProgramNode.Move,
        ProgramNode.Stop, ProgramNode.LookAt {

    record Sequence(List<ProgramNode> steps) implements ProgramNode {
        public Sequence {
            if (steps == null || steps.isEmpty()) throw new IllegalArgumentException("steps required");
            for (ProgramNode n : steps) if (n == null) throw new IllegalArgumentException("steps must not contain null");
            steps = List.copyOf(steps);
        }
    }

    /** Repeat body up to maxIterations times; until==null means repeat maxIterations times. */
    record Loop(int maxIterations, Condition until, ProgramNode body) implements ProgramNode {
        public Loop {
            if (maxIterations <= 0) throw new IllegalArgumentException("maxIterations must be > 0");
            if (body == null) throw new IllegalArgumentException("body required");
        }
    }

    /** Nested loop with explicit outer/inner bounds; until applies to the inner loop. */
    record NestedLoop(int maxOuterIterations, int maxInnerIterations, Condition until,
                      ProgramNode body) implements ProgramNode {
        public NestedLoop {
            if (maxOuterIterations <= 0 || maxInnerIterations <= 0)
                throw new IllegalArgumentException("loop bounds must be > 0");
            if (body == null) throw new IllegalArgumentException("body required");
        }
    }

    record Conditional(Condition condition, ProgramNode thenBranch, ProgramNode elseBranch) implements ProgramNode {
        public Conditional {
            if (condition == null) throw new IllegalArgumentException("condition required");
            if (thenBranch == null) throw new IllegalArgumentException("thenBranch required");
        }
    }

    record Wait(int ticks) implements ProgramNode {
        public Wait { if (ticks <= 0) throw new IllegalArgumentException("ticks must be > 0"); }
    }

    /** Named subroutine reference with textual parameters (TASK). */
    record Task(String name, Map<String, String> params) implements ProgramNode {
        public Task {
            if (name == null || name.isBlank()) throw new IllegalArgumentException("name required");
            params = copyParams(params);
        }
    }

    /** Named subroutine reference with textual parameters (SUBTASK). */
    record Subtask(String name, Map<String, String> params) implements ProgramNode {
        public Subtask {
            if (name == null || name.isBlank()) throw new IllegalArgumentException("name required");
            params = copyParams(params);
        }
    }

    record Retry(int maxAttempts, ProgramNode body) implements ProgramNode {
        public Retry {
            if (maxAttempts <= 0) throw new IllegalArgumentException("maxAttempts must be > 0");
            if (body == null) throw new IllegalArgumentException("body required");
        }
    }

    record Fallback(List<ProgramNode> alternatives) implements ProgramNode {
        public Fallback {
            if (alternatives == null || alternatives.isEmpty())
                throw new IllegalArgumentException("alternatives required");
            for (ProgramNode n : alternatives) if (n == null) throw new IllegalArgumentException("null alternative");
            alternatives = List.copyOf(alternatives);
        }
    }

    /** Movement action primitive toward a precise goal using the given movement mode. */
    record Move(MovementMode mode, GoalSpec goal) implements ProgramNode {
        public Move {
            if (mode == null || goal == null) throw new IllegalArgumentException("mode and goal required");
        }
    }

    /** Stop and hold position (execution-layer primitive). */
    record Stop() implements ProgramNode {}

    /** Turn to the given orientation (execution-layer primitive, no movement). */
    record LookAt(float yawDegrees, float pitchDegrees) implements ProgramNode {
        public LookAt {
            if (!Float.isFinite(yawDegrees) || !Float.isFinite(pitchDegrees))
                throw new IllegalArgumentException("orientation must be finite");
        }
    }

    private static Map<String, String> copyParams(Map<String, String> params) {
        if (params == null) return Map.of();
        for (Map.Entry<String, String> e : params.entrySet()) {
            if (e.getKey() == null || e.getKey().isBlank() || e.getValue() == null)
                throw new IllegalArgumentException("params must have non-blank keys and non-null values");
        }
        return Map.copyOf(params);
    }
}
