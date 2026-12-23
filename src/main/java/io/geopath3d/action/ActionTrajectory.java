package io.geopath3d.action;

import io.geopath3d.math.Vector3;

import java.util.List;

/** Per-tick discrete trajectory of one action (tick 0 is the start state, tick n the end). */
public record ActionTrajectory(List<Sample> samples) {
    public record Sample(int tick, Vector3 position, Vector3 velocity, boolean onGround) {
        public Sample {
            if (position == null || velocity == null) throw new IllegalArgumentException("position/velocity required");
        }
    }

    public ActionTrajectory {
        if (samples == null || samples.size() < 2) throw new IllegalArgumentException("trajectory needs start and end samples");
        samples = List.copyOf(samples);
    }

    public Sample start() { return samples.get(0); }
    public Sample end() { return samples.get(samples.size() - 1); }
    public int ticks() { return samples.size() - 1; }
    public List<Vector3> positions() {
        java.util.List<Vector3> out = new java.util.ArrayList<>(samples.size());
        for (Sample s : samples) out.add(s.position());
        return out;
    }

    /** Highest point (reference/feet y) reached during the trajectory. */
    public double peakY() {
        double m = Double.NEGATIVE_INFINITY;
        for (Sample s : samples) m = Math.max(m, s.position().y());
        return m;
    }
}
