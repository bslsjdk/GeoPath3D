package io.geopath3d.api.goal;

import io.geopath3d.api.MovementMode;

import java.util.List;
import java.util.Set;

/** Result of resolving a GoalSpec against a snapshot/player context (contract §11). */
public record GoalResolution(Status status, GoalType type, List<ResolvedGoal> candidates,
                             Set<MovementMode> requiredModes, List<String> diagnostics) {

    public enum Status { RESOLVED, UNREACHABLE, GOAL_BLOCKED, UNLOADED, UNSUPPORTED, UNKNOWN_ENTITY }

    public GoalResolution {
        if (status == null || type == null) throw new IllegalArgumentException("status and type required");
        candidates = copyList(candidates, "candidates");
        requiredModes = copySet(requiredModes, "requiredModes");
        diagnostics = copyList(diagnostics, "diagnostics");
        if (status == Status.RESOLVED && candidates.isEmpty())
            throw new IllegalArgumentException("RESOLVED requires at least one candidate");
    }

    private static <T> List<T> copyList(List<T> source, String field) {
        if (source == null) return List.of();
        for (T value : source) if (value == null) throw new IllegalArgumentException(field + " must not contain null");
        return List.copyOf(source);
    }

    private static <T> Set<T> copySet(Set<T> source, String field) {
        if (source == null) return Set.of();
        for (T value : source) if (value == null) throw new IllegalArgumentException(field + " must not contain null");
        return Set.copyOf(source);
    }

    public boolean resolved() { return status == Status.RESOLVED && !candidates.isEmpty(); }

    public ResolvedGoal best() { return candidates.isEmpty() ? null : candidates.get(0); }
}
