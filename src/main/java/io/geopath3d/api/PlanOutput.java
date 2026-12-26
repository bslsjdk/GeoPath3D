package io.geopath3d.api;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.api.goal.ResolvedGoal;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.planning.SearchStatistics;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.TimedPath;

import java.util.List;

/**
 * Unified plan envelope consumed by the mc-ai adapter (contract §13). Only a SUCCESS output
 * whose path is VALID is executable; every other status is an explicit refusal.
 */
public record PlanOutput(
        long planId,
        String protocolVersion,
        long requestId,
        PlanStatus status,
        Path path,
        List<Action> actions,
        TimedPath timedPath,
        ActionTrajectory trajectory,
        ResolvedGoal resolvedGoal,
        List<Precondition> preconditions,
        ExpectedMotionState expectedMotionState,
        long environmentVersion,
        RegionVersion regionVersion,
        long validUntilTick,
        SearchStatistics statistics,
        List<String> diagnostics) {

    /** One precondition the plan relies on (e.g. start support, resolved goal, chunk coverage). */
    public record Precondition(String kind, String detail, boolean satisfied) {
        public Precondition {
            if (kind == null || kind.isBlank()) throw new IllegalArgumentException("kind required");
            if (detail == null) detail = "";
        }
    }

    /** Expected terminal motion state for arrival verification. */
    public record ExpectedMotionState(Vector3 position, Vector3 velocity, boolean onGround, float yawDegrees) {
        public ExpectedMotionState {
            if (position == null || velocity == null) throw new IllegalArgumentException("position/velocity required");
            if (Float.isInfinite(yawDegrees)) throw new IllegalArgumentException("yaw must be finite or NaN");
        }
    }

    public PlanOutput {
        if (status == null) throw new IllegalArgumentException("status required");
        if (protocolVersion == null || protocolVersion.isBlank())
            throw new IllegalArgumentException("protocolVersion required");
        actions = checkedCopy(actions, "actions");
        preconditions = checkedCopy(preconditions, "preconditions");
        diagnostics = checkedCopy(diagnostics, "diagnostics");
    }

    private static <T> List<T> checkedCopy(List<T> source, String field) {
        if (source == null) return List.of();
        for (T value : source) {
            if (value == null) throw new IllegalArgumentException(field + " must not contain null");
        }
        return List.copyOf(source);
    }

    public boolean executable() {
        return status == PlanStatus.SUCCESS && path != null
                && path.validationStatus() == Path.ValidationStatus.VALID;
    }
}
