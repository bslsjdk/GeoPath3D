package io.geopath3d.interaction;

import java.util.List;

/** Spatial plan for placing a block; mc-ai executes and verifies the post-condition. */
public record PlacePlan(InteractionStatus status, List<InteractionStand> stands, Verification verification,
                        List<String> preconditions, List<String> diagnostics) {
    public PlacePlan {
        if (status == null) throw new IllegalArgumentException("status required");
        stands = copy(stands, "stands");
        preconditions = copy(preconditions, "preconditions");
        diagnostics = copy(diagnostics, "diagnostics");
        if (status == InteractionStatus.OK && (stands.isEmpty() || verification == null))
            throw new IllegalArgumentException("OK requires stands and verification");
    }

    static <T> List<T> copy(List<T> source, String field) {
        if (source == null) return List.of();
        for (T value : source) if (value == null) throw new IllegalArgumentException(field + " must not contain null");
        return List.copyOf(source);
    }

    public boolean executable() { return status == InteractionStatus.OK && verification != null; }
}
