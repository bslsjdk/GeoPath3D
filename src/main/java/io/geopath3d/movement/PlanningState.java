package io.geopath3d.movement;

import io.geopath3d.math.Vector3;

/** Reference-point position of the moving agent. */
public record PlanningState(Vector3 position) {
    public PlanningState {
        if (position == null) throw new IllegalArgumentException("position required");
    }
}
