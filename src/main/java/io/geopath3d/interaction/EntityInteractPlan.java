package io.geopath3d.interaction;

import java.util.List;

/** Spatial plan for interacting with an entity; mc-ai verifies the interaction result. */
public record EntityInteractPlan(InteractionStatus status, List<InteractionStand> stands, long entityId,
                                 Verification verification, List<String> preconditions,
                                 List<String> diagnostics) {
    public EntityInteractPlan {
        if (status == null) throw new IllegalArgumentException("status required");
        stands = PlacePlan.copy(stands, "stands");
        preconditions = PlacePlan.copy(preconditions, "preconditions");
        diagnostics = PlacePlan.copy(diagnostics, "diagnostics");
        if (status == InteractionStatus.OK && (stands.isEmpty() || verification == null))
            throw new IllegalArgumentException("OK requires stands and verification");
    }

    public boolean executable() { return status == InteractionStatus.OK && verification != null; }
}
