package io.geopath3d.view;

import io.geopath3d.math.Vector3;

/**
 * Camera pose. The camera position is deliberately independent from the moving agent's
 * collision box: in Minecraft the eye/camera position differs from the player's feet position.
 */
public record CameraPose(Vector3 position, ViewDirection direction) {
    public CameraPose {
        if (position == null || direction == null) throw new IllegalArgumentException("position and direction required");
    }
    public static CameraPose of(Vector3 position, double yaw, double pitch) {
        return new CameraPose(position, ViewDirection.of(yaw, pitch));
    }
    public CameraPose withPosition(Vector3 p) { return new CameraPose(p, direction); }
    public CameraPose withDirection(ViewDirection d) { return new CameraPose(position, d); }
    public Vector3 forward() { return direction.forward(); }
}
