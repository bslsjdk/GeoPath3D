package io.geopath3d.support;

import io.geopath3d.math.Vector3;

/**
 * Result of testing a moving body's footprint against a support surface.
 * Three concepts are kept separate: geometric contact (touching), effective support
 * (enough area + compatible normal), and stability (dynamic, handled by motion state).
 */
public final class Contact {
    private final boolean touching;
    private final double contactArea;
    private final Vector3 surfaceNormal;
    private final double signedGap;

    public Contact(boolean touching, double contactArea, Vector3 surfaceNormal, double signedGap) {
        this.touching = touching;
        this.contactArea = Math.max(0, contactArea);
        this.surfaceNormal = surfaceNormal;
        this.signedGap = signedGap;
    }

    public static Contact none(double gap) { return new Contact(false, 0, null, gap); }

    public boolean touching() { return touching; }
    public double contactArea() { return contactArea; }
    public Vector3 surfaceNormal() { return surfaceNormal; }
    public double signedGap() { return signedGap; }
    public String toString() {
        return "Contact{touching=" + touching + ", area=" + contactArea + ", n=" + surfaceNormal + ", gap=" + signedGap + "}";
    }
}
