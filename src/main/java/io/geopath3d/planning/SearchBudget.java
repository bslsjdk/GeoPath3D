package io.geopath3d.planning;

/** Hard resource limits. Every limit is checked in the search loop and is testable. */
public final class SearchBudget {
    private final long maxElapsedNanos;
    private final int maxExpandedNodes;
    private final int maxCollisionChecks;
    private final int maxDiscoveredNodes;
    private final int maxFrontierEntries;

    public SearchBudget(long maxElapsedNanos, int maxExpandedNodes, int maxCollisionChecks,
                        int maxDiscoveredNodes, int maxFrontierEntries) {
        if (maxElapsedNanos <= 0 || maxExpandedNodes <= 0 || maxCollisionChecks <= 0
                || maxDiscoveredNodes <= 0 || maxFrontierEntries <= 0) {
            throw new IllegalArgumentException("all budget limits must be positive");
        }
        this.maxElapsedNanos = maxElapsedNanos;
        this.maxExpandedNodes = maxExpandedNodes;
        this.maxCollisionChecks = maxCollisionChecks;
        this.maxDiscoveredNodes = maxDiscoveredNodes;
        this.maxFrontierEntries = maxFrontierEntries;
    }

    public static SearchBudget unlimited() {
        return new SearchBudget(Long.MAX_VALUE / 4, Integer.MAX_VALUE, Integer.MAX_VALUE, Integer.MAX_VALUE, Integer.MAX_VALUE);
    }

    public static SearchBudget of(long maxElapsedNanos, int maxExpandedNodes, int maxCollisionChecks,
                                  int maxDiscoveredNodes, int maxFrontierEntries) {
        return new SearchBudget(maxElapsedNanos, maxExpandedNodes, maxCollisionChecks, maxDiscoveredNodes, maxFrontierEntries);
    }

    public long maxElapsedNanos() { return maxElapsedNanos; }
    public int maxExpandedNodes() { return maxExpandedNodes; }
    public int maxCollisionChecks() { return maxCollisionChecks; }
    public int maxDiscoveredNodes() { return maxDiscoveredNodes; }
    public int maxFrontierEntries() { return maxFrontierEntries; }
}
