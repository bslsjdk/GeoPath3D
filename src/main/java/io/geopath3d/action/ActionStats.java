package io.geopath3d.action;

/**
 * PHASE-22: per-planning-query cost counters for the action model. A fresh instance is created
 * per planning request (bound to its checker), never shared across queries.
 */
public final class ActionStats {
    private long generatedEdges, acceptedEdges, rejectedEdges;
    private long walkAttempts, jumpAttempts, fallAttempts;
    private long simulationTicks, verificationTicks;
    private long collisionQueries;
    private long successCacheHits, failureCacheHits;
    private long candidateNanos, simulationNanos, verificationNanos;
    private long candidateFiltered;

    public void incGenerated() { generatedEdges++; }
    public void incAccepted() { acceptedEdges++; }
    public void incRejected() { rejectedEdges++; }
    public void incWalk() { walkAttempts++; }
    public void incJump() { jumpAttempts++; }
    public void incFall() { fallAttempts++; }
    public void addSimTicks(long n) { simulationTicks += n; }
    public void addVerifyTicks(long n) { verificationTicks += n; }
    public void addCollisionQueries(long n) { collisionQueries += n; }
    public void incSuccessCacheHit() { successCacheHits++; }
    public void incFailureCacheHit() { failureCacheHits++; }
    public void addCandidateNanos(long n) { candidateNanos += n; }
    public void addSimulationNanos(long n) { simulationNanos += n; }
    public void addVerificationNanos(long n) { verificationNanos += n; }
    public void incCandidateFiltered() { candidateFiltered++; }
    public long candidateFiltered() { return candidateFiltered; }

    public long generatedEdges() { return generatedEdges; }
    public long acceptedEdges() { return acceptedEdges; }
    public long rejectedEdges() { return rejectedEdges; }
    public long walkAttempts() { return walkAttempts; }
    public long jumpAttempts() { return jumpAttempts; }
    public long fallAttempts() { return fallAttempts; }
    public long simulationTicks() { return simulationTicks; }
    public long verificationTicks() { return verificationTicks; }
    public long collisionQueries() { return collisionQueries; }
    public long successCacheHits() { return successCacheHits; }
    public long failureCacheHits() { return failureCacheHits; }
    public long candidateNanos() { return candidateNanos; }
    public long simulationNanos() { return simulationNanos; }
    public long verificationNanos() { return verificationNanos; }
}
