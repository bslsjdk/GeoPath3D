package io.geopath3d.collision;

/** Result of a dynamic (two-moving-body) continuous collision test. */
public final class DynamicSweepResult {
    public enum ContactKind { NO_CONTACT, TOUCHING, PENETRATING, UNSUPPORTED }

    private final boolean supported;
    private final ContactKind kind;
    private final double time;          // absolute time of first contact, NaN if none
    private final String reason;

    private DynamicSweepResult(boolean supported, ContactKind kind, double time, String reason) {
        this.supported = supported; this.kind = kind; this.time = time; this.reason = reason;
    }
    public static DynamicSweepResult unsupported(String reason) {
        return new DynamicSweepResult(false, ContactKind.UNSUPPORTED, Double.NaN, reason);
    }
    public static DynamicSweepResult noHit() {
        return new DynamicSweepResult(true, ContactKind.NO_CONTACT, Double.NaN, null);
    }
    public static DynamicSweepResult touching(double t) {
        return new DynamicSweepResult(true, ContactKind.TOUCHING, t, null);
    }
    public static DynamicSweepResult penetrating(double t) {
        return new DynamicSweepResult(true, ContactKind.PENETRATING, t, null);
    }

    public boolean supported() { return supported; }
    public ContactKind kind() { return kind; }
    public boolean hit() { return kind == ContactKind.TOUCHING || kind == ContactKind.PENETRATING; }
    public double time() { return time; }
    public String reason() { return reason; }

    /** Policy-aware collision decision, matching static CCD semantics. */
    public boolean collides(ContactPolicy policy) {
        if (!supported) throw new IllegalStateException("Unsupported dynamic sweep: " + reason);
        if (kind == ContactKind.PENETRATING) return true;
        if (kind == ContactKind.TOUCHING) return policy == ContactPolicy.TOUCHING_IS_COLLISION;
        return false;
    }
    public String toString() {
        return "DynamicSweep{supported=" + supported + ", kind=" + kind + ", t=" + time + ", reason=" + reason + "}";
    }
}
