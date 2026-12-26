package io.geopath3d.api;

/**
 * Version of the GeoPath3D <-> mc-ai integration contract carried by the jar.
 *
 * <p>MAJOR changes are incompatible (field semantics, refusal rules, coordinates/units, API
 * signatures); MINOR changes are backwards-compatible additions. The same version is written to
 * the jar manifest under {@link #MANIFEST_ATTRIBUTE} and documented in
 * {@code docs/INTEGRATION_CONTRACT.md}.
 */
public final class ProtocolVersion {
    public static final int MAJOR = 1;
    public static final int MINOR = 0;
    public static final String VERSION = MAJOR + "." + MINOR;
    public static final String MANIFEST_ATTRIBUTE = "GeoPath3D-Protocol-Version";

    private ProtocolVersion() {}

    /** True when an adapter built for {@code adapterMajor} can talk to this jar. */
    public static boolean isCompatible(int adapterMajor) {
        return adapterMajor == MAJOR;
    }
}
