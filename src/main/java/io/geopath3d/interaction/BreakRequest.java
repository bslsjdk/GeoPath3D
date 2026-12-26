package io.geopath3d.interaction;

/** Break the block at (x,y,z); {@code expectedStateAfter} is verified by mc-ai. */
public record BreakRequest(int x, int y, int z, String expectedStateAfter, int timeoutTicks) {
    public BreakRequest {
        if (expectedStateAfter == null || expectedStateAfter.isBlank())
            throw new IllegalArgumentException("expectedStateAfter required");
        if (timeoutTicks <= 0) throw new IllegalArgumentException("timeoutTicks must be > 0");
    }
}
