package io.geopath3d.collision;

/** Result of a dynamic (two-moving-body) continuous collision test. */
public final class DynamicSweepResult {
    private final boolean supported;
    private final boolean hit;
    private final double time;          // absolute time of first contact, NaN if none
    private final String reason;

    private DynamicSweepResult(boolean supported, boolean hit, double time, String reason) {
        this.supported = supported; this.hit = hit; this.time = time; this.reason = reason;
    }
    public static DynamicSweepResult unsupported(String reason) { return new DynamicSweepResult(false, false, Double.NaN, reason); }
    public static DynamicSweepResult noHit() { return new DynamicSweepResult(true, false, Double.NaN, null); }
    public static DynamicSweepResult hit(double t) { return new DynamicSweepResult(true, true, t, null); }

    public boolean supported() { return supported; }
    public boolean hit() { return hit; }
    public double time() { return time; }
    public String reason() { return reason; }
    public String toString() { return "DynamicSweep{supported=" + supported + ", hit=" + hit + ", t=" + time + ", reason=" + reason + "}"; }
}
