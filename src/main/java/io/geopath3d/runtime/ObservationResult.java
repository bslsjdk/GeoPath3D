package io.geopath3d.runtime;

import java.util.List;

/**
 * PHASE-26 P0-4/P1-5: explicit observation outcome. An empty list must NOT mean both "no entities"
 * and "could not observe":
 *  - SUCCESS_WITH_ENTITIES: observation succeeded and entities were found;
 *  - SUCCESS_NO_ENTITIES: observation succeeded, nothing relevant nearby;
 *  - NOT_INITIALIZED: the observation source has not produced a first snapshot yet;
 *  - FAILED: observation threw or returned invalid data (reason recorded);
 *  - EXPIRED: the last successful observation is older than its validity window.
 */
public record ObservationResult(Status status, List<EntityObservation> observations,
                                long observedTick, long revision, String reason) {
    public enum Status { SUCCESS_WITH_ENTITIES, SUCCESS_NO_ENTITIES, NOT_INITIALIZED, FAILED, EXPIRED }

    public ObservationResult {
        if (status == null) throw new IllegalArgumentException("status required");
        observations = observations == null ? List.of() : List.copyOf(observations);
        reason = reason == null ? "" : reason;
    }

    public static ObservationResult withEntities(List<EntityObservation> obs, long tick, long revision) {
        return new ObservationResult(Status.SUCCESS_WITH_ENTITIES, obs, tick, revision, "");
    }
    public static ObservationResult noEntities(long tick, long revision) {
        return new ObservationResult(Status.SUCCESS_NO_ENTITIES, List.of(), tick, revision, "");
    }
    public static ObservationResult notInitialized() {
        return new ObservationResult(Status.NOT_INITIALIZED, List.of(), -1, -1, "observation not initialized");
    }
    public static ObservationResult failed(String reason) {
        return new ObservationResult(Status.FAILED, List.of(), -1, -1, reason);
    }
    public static ObservationResult expired(long lastTick, long revision, String reason) {
        return new ObservationResult(Status.EXPIRED, List.of(), lastTick, revision, reason);
    }

    /** True when dynamic obstacles are available and provably collected (possibly empty). */
    public boolean usableForPlanning() {
        return status == Status.SUCCESS_WITH_ENTITIES || status == Status.SUCCESS_NO_ENTITIES;
    }
    public boolean failedOrMissing() { return !usableForPlanning(); }
}
