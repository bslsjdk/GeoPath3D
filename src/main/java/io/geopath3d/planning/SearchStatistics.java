package io.geopath3d.planning;

/** Per-query statistics; never shared between queries. */
public final class SearchStatistics {
    private int expandedNodes;
    private int discoveredNodes;
    private int collisionChecks;
    private int frontierPeak;
    private int generatedEdges;
    private int losChecks;
    private long elapsedNanos;
    // PHASE-22: planning phase timings and action-model counters (nanoseconds / counts).
    private long candidateNanos, simulationNanos, verificationNanos, searchNanos, reconstructNanos;
    private long actionGeneratedEdges, actionAcceptedEdges, actionRejectedEdges;
    private long walkAttempts, jumpAttempts, fallAttempts, simTicks, verifyTicks;
    private long actionCacheHits, failureCacheHits, candidateFiltered;
    private long nodeCount;

    public void incExpanded() { expandedNodes++; }
    public void incDiscovered() { discoveredNodes++; }
    public void addCollisionChecks(int n) { collisionChecks += n; }
    public void incGeneratedEdges() { generatedEdges++; }
    public void incLosChecks() { losChecks++; }
    public void observeFrontier(int size) { if (size > frontierPeak) frontierPeak = size; }
    public void setElapsedNanos(long n) { elapsedNanos = n; }

    public int expandedNodes() { return expandedNodes; }
    public int discoveredNodes() { return discoveredNodes; }
    public int collisionChecks() { return collisionChecks; }
    public int frontierPeak() { return frontierPeak; }
    public int generatedEdges() { return generatedEdges; }
    public int losChecks() { return losChecks; }
    public long elapsedNanos() { return elapsedNanos; }

    public void addCandidateNanos(long n) { candidateNanos += n; }
    public void addSimulationNanos(long n) { simulationNanos += n; }
    public void addVerificationNanos(long n) { verificationNanos += n; }
    public void addSearchNanos(long n) { searchNanos += n; }
    public void addReconstructNanos(long n) { reconstructNanos += n; }
    public void addActionStats(io.geopath3d.action.ActionStats a) {
        if (a == null) return;
        actionGeneratedEdges += a.generatedEdges(); actionAcceptedEdges += a.acceptedEdges();
        actionRejectedEdges += a.rejectedEdges(); walkAttempts += a.walkAttempts();
        jumpAttempts += a.jumpAttempts(); fallAttempts += a.fallAttempts();
        simTicks += a.simulationTicks(); verifyTicks += a.verificationTicks();
        actionCacheHits += a.successCacheHits(); failureCacheHits += a.failureCacheHits();
        candidateNanos += a.candidateNanos(); simulationNanos += a.simulationNanos();
        verificationNanos += a.verificationNanos(); candidateFiltered += a.candidateFiltered();
    }
    public void setNodeCount(long n) { nodeCount = n; }
    public long candidateNanos() { return candidateNanos; }
    public long simulationNanos() { return simulationNanos; }
    public long verificationNanos() { return verificationNanos; }
    public long searchNanos() { return searchNanos; }
    public long reconstructNanos() { return reconstructNanos; }
    public long actionGeneratedEdges() { return actionGeneratedEdges; }
    public long actionAcceptedEdges() { return actionAcceptedEdges; }
    public long actionRejectedEdges() { return actionRejectedEdges; }
    public long walkAttempts() { return walkAttempts; }
    public long jumpAttempts() { return jumpAttempts; }
    public long fallAttempts() { return fallAttempts; }
    public long simTicks() { return simTicks; }
    public long verifyTicks() { return verifyTicks; }
    public long actionCacheHits() { return actionCacheHits; }
    public long failureCacheHits() { return failureCacheHits; }
    public long candidateFiltered() { return candidateFiltered; }
    public long nodeCount() { return nodeCount; }
}
