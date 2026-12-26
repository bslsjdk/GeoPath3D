package io.geopath3d.interaction;

/** Interact with an observed entity; mc-ai verifies the interaction result. */
public record EntityRequest(long entityId, String expectedState, int timeoutTicks) {
    public EntityRequest {
        if (expectedState == null || expectedState.isBlank())
            throw new IllegalArgumentException("expectedState required");
        if (timeoutTicks <= 0) throw new IllegalArgumentException("timeoutTicks must be > 0");
    }
}
