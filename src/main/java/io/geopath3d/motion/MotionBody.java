package io.geopath3d.motion;

import io.geopath3d.math.Vector3;

/** Mutable dynamic body state: position, velocity, current state. Owned by one simulation. */
public final class MotionBody {
    private Vector3 position;
    private Vector3 velocity;
    private MotionState state;
    private double groundY;

    public MotionBody(Vector3 position, Vector3 velocity, MotionState state) {
        if (position == null || velocity == null || state == null) throw new IllegalArgumentException("arguments required");
        this.position = position; this.velocity = velocity; this.state = state;
        this.groundY = position.y();
    }

    public Vector3 position() { return position; }
    public Vector3 velocity() { return velocity; }
    public MotionState state() { return state; }
    public double groundY() { return groundY; }

    void set(Vector3 p, Vector3 v, MotionState s, double gy) {
        this.position = p; this.velocity = v; this.state = s; this.groundY = gy;
    }

    public MotionState.Phase phase() {
        if (state == MotionState.GROUNDED) return MotionState.Phase.STANDING;
        return velocity.y() > 1e-9 ? MotionState.Phase.ASCENDING
                : velocity.y() < -1e-9 ? MotionState.Phase.DESCENDING : MotionState.Phase.LANDING;
    }
}
