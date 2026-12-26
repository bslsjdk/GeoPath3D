package io.geopath3d.interaction;

/** Open/interact with the container block at (x,y,z); mc-ai verifies the opened screen. */
public record ContainerRequest(BlockDescriptor container, int x, int y, int z,
                               String expectedScreen, int timeoutTicks) {
    public ContainerRequest {
        if (container == null) throw new IllegalArgumentException("container required");
        if (expectedScreen == null || expectedScreen.isBlank())
            throw new IllegalArgumentException("expectedScreen required");
        if (timeoutTicks <= 0) throw new IllegalArgumentException("timeoutTicks must be > 0");
    }
}
