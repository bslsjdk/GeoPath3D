package io.geopath3d.interaction;

import io.geopath3d.api.goal.Direction;

/**
 * Place {@code block} into the cell adjacent to the clicked block (targetX,targetY,targetZ) on
 * the given face. u,v in [0,1] select the point on that face.
 */
public record PlaceRequest(BlockDescriptor block, int targetX, int targetY, int targetZ,
                           Direction face, double u, double v, int timeoutTicks) {
    public PlaceRequest {
        if (block == null) throw new IllegalArgumentException("block required");
        if (face == null) throw new IllegalArgumentException("face required");
        if (!(u >= 0 && u <= 1) || !(v >= 0 && v <= 1))
            throw new IllegalArgumentException("u,v must be within [0,1]");
        if (timeoutTicks <= 0) throw new IllegalArgumentException("timeoutTicks must be > 0");
    }
    public PlaceRequest(BlockDescriptor block, int targetX, int targetY, int targetZ, Direction face,
                        int timeoutTicks) {
        this(block, targetX, targetY, targetZ, face, 0.5, 0.5, timeoutTicks);
    }
}
