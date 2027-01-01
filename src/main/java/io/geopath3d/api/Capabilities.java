package io.geopath3d.api;

import io.geopath3d.action.ActionKind;
import io.geopath3d.api.goal.GoalType;

import java.util.Set;

/**
 * Immutable capability report for an integration adapter. Adapters must consult this instead
 * of assuming a goal type, movement mode or action is supported. Unknown/unsupported entries
 * are deliberately absent, never guessed.
 */
public record Capabilities(
        String protocolVersion,
        Set<GoalType> supportedGoalTypes,
        Set<MovementMode> supportedMovementModes,
        Set<ActionKind> supportedActions,
        Set<String> supportedPlanKinds,
        Limits limits,
        String motionModel,
        String dynamicEntityModel,
        Set<String> worldStateRequirements) {

    public Capabilities {
        if (protocolVersion == null || protocolVersion.isBlank())
            throw new IllegalArgumentException("protocolVersion required");
        if (supportedGoalTypes == null || supportedMovementModes == null || supportedActions == null
                || supportedPlanKinds == null || limits == null || motionModel == null
                || dynamicEntityModel == null || worldStateRequirements == null)
            throw new IllegalArgumentException("capabilities fields must not be null");
        supportedGoalTypes = checkedCopy(supportedGoalTypes, "supportedGoalTypes");
        supportedMovementModes = checkedCopy(supportedMovementModes, "supportedMovementModes");
        supportedActions = checkedCopy(supportedActions, "supportedActions");
        supportedPlanKinds = checkedCopy(supportedPlanKinds, "supportedPlanKinds");
        worldStateRequirements = checkedCopy(worldStateRequirements, "worldStateRequirements");
    }

    private static <T> Set<T> checkedCopy(Set<T> source, String field) {
        for (T value : source) {
            if (value == null) throw new IllegalArgumentException(field + " must not contain null");
        }
        return Set.copyOf(source);
    }

    /** Implementation limits and thresholds; adapters read these instead of hard-coding them. */
    public record Limits(int maxExpansions, int maxWaitTicks, int maxScheduleLeadTicks,
                         double atRestVelocityThreshold, int maxProgramDepth,
                         int maxIterationsPerLoop, int maxProgramNodes, long maxProgramSteps,
                         int maxSnapshotBlocksPerSlice, double defaultInteractionReach,
                         double eyeHeight) {
        public Limits {
            if (maxExpansions <= 0 || maxWaitTicks < 0 || maxScheduleLeadTicks < 0
                    || !(atRestVelocityThreshold > 0) || maxProgramDepth <= 0
                    || maxIterationsPerLoop <= 0 || maxProgramNodes <= 0 || maxProgramSteps <= 0
                    || maxSnapshotBlocksPerSlice <= 0 || !(defaultInteractionReach > 0)
                    || !(eyeHeight > 0))
                throw new IllegalArgumentException("limits must be positive (wait ticks may be 0)");
        }
    }

    public boolean supportsGoalType(GoalType type) {
        return type != null && supportedGoalTypes.contains(type);
    }

    public boolean supportsMovementMode(MovementMode mode) {
        return mode != null && supportedMovementModes.contains(mode);
    }

    /**
     * True only for modes accepted by {@link PlannerRequestBuilder#mode(MovementMode)} in the
     * facade (WALK/SPRINT/SNEAK). Other supported movement modes (STEP_UP/STEP_DOWN/JUMP/FALL/
     * WAIT/STOP/LOOK_AT) are action or execution primitives and are not request modes.
     */
    public boolean supportsRequestMode(MovementMode mode) {
        return requestModeSupported(mode);
    }

    /** Static form of {@link #supportsRequestMode(MovementMode)} for capability-matrix checks. */
    public static boolean requestModeSupported(MovementMode mode) {
        return mode == MovementMode.WALK || mode == MovementMode.SPRINT || mode == MovementMode.SNEAK;
    }

    public boolean supportsAction(ActionKind kind) {
        return kind != null && supportedActions.contains(kind);
    }
}
