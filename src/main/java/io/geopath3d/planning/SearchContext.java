package io.geopath3d.planning;

import io.geopath3d.validation.MotionChecker;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.NeighborConsumer;
import io.geopath3d.movement.NeighborGenerator;
import io.geopath3d.movement.PlanningState;
import io.geopath3d.environment.EnvironmentSnapshot;

/**
 * Per-query search state: budget counters, cancellation and statistics. Owned by a single search
 * task; never shared across queries. Provides checked movement and neighbor generation helpers.
 */
public final class SearchContext {
    private final SearchBudget budget;
    private final CancellationToken cancellation;
    private final long startNanos;
    private final SearchStatistics stats = new SearchStatistics();
    private final MovementProfile profile;
    private final EnvironmentSnapshot snapshot;
    private final NeighborGenerator neighbors;
    private final MotionChecker checker;
    private int collisionChecks;
    private int discovered;
    private int frontier;
    private boolean budgetExceeded;
    private String budgetReason;

    public SearchContext(SearchBudget budget, CancellationToken cancellation, MovementProfile profile,
                         EnvironmentSnapshot snapshot, NeighborGenerator neighbors, MotionChecker checker) {
        if (budget == null || cancellation == null || profile == null || snapshot == null || neighbors == null || checker == null) {
            throw new IllegalArgumentException("arguments required");
        }
        this.budget = budget; this.cancellation = cancellation; this.profile = profile;
        this.snapshot = snapshot; this.neighbors = neighbors; this.checker = checker;
        this.startNanos = System.nanoTime();
    }

    public SearchBudget budget() { return budget; }
    public CancellationToken cancellation() { return cancellation; }
    public SearchStatistics stats() { return stats; }
    public MovementProfile profile() { return profile; }
    public EnvironmentSnapshot snapshot() { return snapshot; }
    public NeighborGenerator neighbors() { return neighbors; }
    public MotionChecker checker() { return checker; }
    public boolean budgetExceeded() { return budgetExceeded; }
    public String budgetReason() { return budgetReason; }
    public boolean cancelled() { return cancellation.isCancelled(); }

    public long elapsedNanos() { return System.nanoTime() - startNanos; }

    public boolean checkStop() {
        if (cancellation.isCancelled()) return true;
        if (budgetExceeded) return true;
        if (elapsedNanos() > budget.maxElapsedNanos()) { exceed("maxElapsedNanos"); return true; }
        return false;
    }

    public boolean tryExpand() {
        if (checkStop()) return false;
        if (stats.expandedNodes() + 1 > budget.maxExpandedNodes()) { exceed("maxExpandedNodes"); return false; }
        return true;
    }

    public boolean tryDiscover() {
        if (checkStop()) return false;
        if (discovered + 1 > budget.maxDiscoveredNodes()) { exceed("maxDiscoveredNodes"); return false; }
        discovered++;
        stats.incDiscovered();
        return true;
    }

    public boolean observeFrontier(int size) {
        frontier = size;
        stats.observeFrontier(size);
        if (size > budget.maxFrontierEntries()) { exceed("maxFrontierEntries"); return false; }
        return true;
    }

    public void incFrontierSize(int size) { observeFrontier(size); }

    /** Counts and limits collision checks. Returns false if budget exceeded. */
    public boolean countCollisionCheck(int n) {
        collisionChecks += n;
        stats.addCollisionChecks(n);
        if (collisionChecks > budget.maxCollisionChecks()) { exceed("maxCollisionChecks"); return false; }
        return true;
    }

    public MoveCheck checkMove(Vector3 from, Vector3 to) {
        if (checkStop()) return MoveCheck.reject(budgetReason != null ? budgetReason : "cancelled", 0);
        MoveCheck r = checker.check(from, to);
        countCollisionCheck(r.collisionChecks());
        return r;
    }

    public void generateNeighbors(PlanningState current, NeighborConsumer consumer) {
        neighbors.generate(current, profile, snapshot, (next, primitive, cost) -> {
            if (budgetExceeded) return;
            consumer.accept(next, primitive, cost);
        });
    }

    public void exceed(String reason) {
        if (!budgetExceeded) { budgetExceeded = true; budgetReason = reason; }
    }

    public void finish() {
        stats.setElapsedNanos(elapsedNanos());
    }
}
