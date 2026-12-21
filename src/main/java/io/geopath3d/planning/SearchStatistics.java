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
}
