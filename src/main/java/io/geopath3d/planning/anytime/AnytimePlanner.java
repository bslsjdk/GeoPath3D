package io.geopath3d.planning.anytime;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * Synchronous anytime planning prototype (PHASE-8). Wraps the EXISTING GridSearchPlanner with
 * incrementally increasing budgets; each round may return a PARTIAL (validated) path. The best
 * validated path is retained and only replaced when strictly cheaper (with epsilon). No search
 * state is copied or forked; no thread pool. This is intentionally simple and safe.
 *
 * A callback may observe updates but cannot mutate internal state (it receives immutable
 * SolutionUpdate snapshots). A throwing callback is caught and recorded, never affects search.
 */
public final class AnytimePlanner {
    private static final double EPS = 1e-9;
    private final GeoPath3D facade;
    private final PlannerRequest request;
    private final int[] budgetSchedule;
    private final Consumer<SolutionUpdate> listener;

    private Path best;
    private double bestCost = Double.POSITIVE_INFINITY;
    private int round;
    private boolean finished;
    private boolean cancelled;
    private final List<String> callbackErrors = new ArrayList<>();

    public AnytimePlanner(GeoPath3D facade, PlannerRequest request, int[] budgetSchedule,
                          Consumer<SolutionUpdate> listener) {
        if (facade == null || request == null || budgetSchedule == null || budgetSchedule.length == 0) {
            throw new IllegalArgumentException("arguments required");
        }
        this.facade = facade;
        this.request = request;
        this.budgetSchedule = budgetSchedule.clone();
        this.listener = listener;
    }

    /** Advance one round. Returns true if a new strictly-better solution was published. */
    public boolean advance() {
        if (finished || cancelled || round >= budgetSchedule.length) { finished = true; return false; }
        int maxExpand = budgetSchedule[round++];
        SearchBudget b = SearchBudget.of(request.budget().maxElapsedNanos(), maxExpand,
                request.budget().maxCollisionChecks(), request.budget().maxDiscoveredNodes(),
                request.budget().maxFrontierEntries());
        // Rebuild a request with this budget (all other fields identical).
        PlannerRequest roundReq = rebuildWithBudget(b);
        GridSearchPlanner planner = new GridSearchPlanner(request.algorithm(), request.grid(), request.useOctile());
        PathResult r = planner.plan(roundReq.newContext(), request.start(), request.goal(), request.validator());

        boolean improved = false;
        boolean first = best == null;
        if (r.path() != null && r.solutionValidated()) {
            double cost = r.path().totalLength();
            if (first || cost < bestCost - EPS) {
                best = r.path();
                bestCost = cost;
                improved = true;
                publish(new SolutionUpdate(best, bestCost, first, true, r));
            }
        }
        if (round >= budgetSchedule.length) finished = true;
        return improved;
    }

    /** Run all remaining rounds. Returns number of improvements. */
    public int runAll() {
        int n = 0;
        while (!finished && !cancelled) if (advance()) n++;
        return n;
    }

    public Path currentBest() { return best; }
    public double currentBestCost() { return bestCost; }
    public boolean isFinished() { return finished; }
    public void cancel() { cancelled = true; finished = true; }
    public boolean cancelled() { return cancelled; }
    public List<String> callbackErrors() { return List.copyOf(callbackErrors); }

    private void publish(SolutionUpdate u) {
        if (listener == null) return;
        try { listener.accept(u); }
        catch (RuntimeException ex) { callbackErrors.add(ex.getClass().getSimpleName() + ": " + ex.getMessage()); }
    }

    private PlannerRequest rebuildWithBudget(SearchBudget b) {
        // PlannerRequest is immutable; rebuild via the public builder with identical fields.
        return facade.request()
                .start(request.start()).goal(request.goal()).profile(request.profile())
                .environment(request.snapshot()).grid(request.grid()).algorithm(request.algorithm())
                .budget(b).useOctile(request.useOctile()).build();
    }
}
