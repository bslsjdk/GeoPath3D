package io.geopath3d.api;

/**
 * One capability row: stable id (for example {@code movement.walk} or {@code vehicle.boat}),
 * explicit status, and a human-readable reason. Non-supported rows require a non-blank reason
 * so adapters can surface an actionable refusal instead of silently falling back.
 */
public record CapabilityEntry(String id, CapabilityStatus status, String reason) {
    public CapabilityEntry {
        if (id == null || id.isBlank()) throw new IllegalArgumentException("capability id required");
        if (status == null) throw new IllegalArgumentException("capability status required");
        if (reason == null) reason = "";
        if (status != CapabilityStatus.SUPPORTED && reason.isBlank())
            throw new IllegalArgumentException("reason required for " + status + " capability: " + id);
    }
}
