package io.geopath3d.collision;

import io.geopath3d.math.Vector3;

/**
 * Result of a continuous sweep for fixed-orientation translation. t values are fractions in [0,1].
 * tContact is the first contact (gap == 0), tPenetration is the first time penetration exceeds
 * tolerance; either may be NaN when the corresponding event does not occur in [0,1].
 */
public final class SweepResult {
    private final boolean supported;
    private final boolean hit;
    private final boolean initialOverlap;
    private final double tContact;
    private final double tPenetration;
    private final Vector3 normal;
    private final String reason;

    public SweepResult(boolean supported, boolean hit, boolean initialOverlap, double tContact, double tPenetration, Vector3 normal, String reason) {
        this.supported = supported; this.hit = hit; this.initialOverlap = initialOverlap;
        this.tContact = tContact; this.tPenetration = tPenetration; this.normal = normal; this.reason = reason;
    }

    public static SweepResult unsupported(String reason) {
        return new SweepResult(false, false, false, Double.NaN, Double.NaN, null, reason);
    }
    public static SweepResult noHit() {
        return new SweepResult(true, false, false, Double.NaN, Double.NaN, null, null);
    }
    public static SweepResult hit(double tContact, double tPenetration, Vector3 normal) {
        return new SweepResult(true, true, false, tContact, tPenetration, normal, null);
    }
    public static SweepResult initialOverlap(Vector3 normal) {
        return new SweepResult(true, true, true, 0.0, 0.0, normal, null);
    }

    public boolean supported() { return supported; }
    public boolean hit() { return hit; }
    public boolean initialOverlap() { return initialOverlap; }
    public double tContact() { return tContact; }
    public double tPenetration() { return tPenetration; }
    public Vector3 normal() { return normal; }
    public String reason() { return reason; }

    /** True when the sweep violates the policy (contact counts under TOUCHING_IS_COLLISION). */
    public boolean collides(ContactPolicy policy) {
        if (!supported) throw new IllegalStateException("Unsupported sweep: " + reason);
        if (!hit) return false;
        if (initialOverlap) return true;
        return policy == ContactPolicy.TOUCHING_IS_COLLISION || !Double.isNaN(tPenetration);
    }
}
