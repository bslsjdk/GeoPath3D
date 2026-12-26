package io.geopath3d.interaction;

import java.util.List;

/** Spatial plan for breaking a block; mc-ai executes and verifies the post-condition. */
public record BreakPlan(InteractionStatus status, List<InteractionStand> stands, BlockDescriptor target,
                        Verification verification, List<String> preconditions, List<String> diagnostics) {
    public BreakPlan {
        if (status == null) throw new IllegalArgumentException("status required");
        stands = PlacePlan.copy(stands, "stands");
        preconditions = PlacePlan.copy(preconditions, "preconditions");
        diagnostics = PlacePlan.copy(diagnostics, "diagnostics");
        if (status == InteractionStatus.OK && (stands.isEmpty() || verification == null))
            throw new IllegalArgumentException("OK requires stands and verification");
    }

    public boolean executable() { return status == InteractionStatus.OK && verification != null; }
}
