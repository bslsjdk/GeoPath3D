package io.geopath3d.interaction;

import java.util.List;

/** Spatial plan for opening a container; mc-ai verifies the opened screen. */
public record ContainerPlan(InteractionStatus status, List<InteractionStand> stands,
                            BlockDescriptor container, Verification verification,
                            List<String> preconditions, List<String> diagnostics) {
    public ContainerPlan {
        if (status == null) throw new IllegalArgumentException("status required");
        stands = PlacePlan.copy(stands, "stands");
        preconditions = PlacePlan.copy(preconditions, "preconditions");
        diagnostics = PlacePlan.copy(diagnostics, "diagnostics");
        if (status == InteractionStatus.OK && (stands.isEmpty() || verification == null))
            throw new IllegalArgumentException("OK requires stands and verification");
    }

    public boolean executable() { return status == InteractionStatus.OK && verification != null; }
}
