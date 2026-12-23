package io.geopath3d.action;

import io.geopath3d.math.Vector3;

import java.util.List;

/** Per-tick discrete trajectory of one action (tick 0 is the start state, tick n the end). */
public record ActionTrajectory(List<Sample> samples) {
    /**
     * PHASE-22: the per-tick control input that produced the transition into this sample.
     * Tick 0 (the start state) carries {@link Control#NONE}; tick i (i &gt;= 1) carries the input
     * applied during tick i. forward/sideways are in [-1,1]; jumping is a single-tick button.
     */
    public record Control(double forward, double sideways, boolean jumping) {
        public static final Control NONE = new Control(0.0, 0.0, false);
        public Control {
            if (!Double.isFinite(forward) || !Double.isFinite(sideways))
                throw new IllegalArgumentException("control must be finite");
            if (Math.abs(forward) > 1.0 || Math.abs(sideways) > 1.0)
                throw new IllegalArgumentException("control components must be in [-1,1]");
        }
    }

    public record Sample(int tick, Vector3 position, Vector3 velocity, boolean onGround, Control control) {
        /** Compatibility constructor: a sample with no recorded control. */
        public Sample(int tick, Vector3 position, Vector3 velocity, boolean onGround) {
            this(tick, position, velocity, onGround, Control.NONE);
        }
        public Sample {
            if (position == null || velocity == null) throw new IllegalArgumentException("position/velocity required");
            if (control == null) control = Control.NONE;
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
