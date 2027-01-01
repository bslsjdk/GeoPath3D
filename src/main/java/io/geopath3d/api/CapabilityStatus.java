package io.geopath3d.api;

/**
 * Explicit capability state for adapter preflight checks. A capability must never be inferred
 * from the absence of an error: consumers read this state (and its reason) instead of guessing.
 */
public enum CapabilityStatus {
    /** Implemented and backed by engine tests; real-client evidence is recorded separately. */
    SUPPORTED,
    /** Implemented or proposed but not yet verified against a real Minecraft client. */
    UNVERIFIED,
    /** Not implemented; callers must not send actions or plan with this capability. */
    UNSUPPORTED
}
