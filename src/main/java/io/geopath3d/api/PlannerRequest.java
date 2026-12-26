package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;

import java.util.List;

/**
 * Immutable request: start, goal, move profile, environment snapshot, grid, algorithm, budget,
 * cancellation. No view parameters in the first version, by design.
 */
public final class PlannerRequest {
    private final Vector3 start, goal;
    private final MovementProfile profile;
    private final EnvironmentSnapshot snapshot;
    private final GridSpec grid;
    private final SearchAlgorithm algorithm;
    private final SearchBudget budget;
    private final CancellationToken cancellation;
    private final ContactPolicy policy;
    private final boolean useOctile;
    private final PathValidator validator;
    private final io.geopath3d.validation.MotionChecker checker;

    PlannerRequest(Vector3 start, Vector3 goal, MovementProfile profile, EnvironmentSnapshot snapshot,
                   GridSpec grid, SearchAlgorithm algorithm, SearchBudget budget, CancellationToken cancellation,
                   ContactPolicy policy, boolean useOctile) {
        if (start == null || goal == null || profile == null || snapshot == null || grid == null
                || algorithm == null || budget == null || cancellation == null || policy == null) {
            throw new IllegalArgumentException("all request fields required");
        }
        this.start = start; this.goal = goal; this.profile = profile; this.snapshot = snapshot;
        this.grid = grid; this.algorithm = algorithm; this.budget = budget;
        this.cancellation = cancellation; this.policy = policy; this.useOctile = useOctile;
        CollisionWorld world = new CollisionWorld(snapshot);
        // PHASE-21: a profile with per-tick motion parameters uses the unified action model for
        // edge checks (WALK/STEP_UP/STEP_DOWN/JUMP/FALL); earlier profiles keep the straight-line
        // checker unchanged.
        this.checker = profile.motion() != null
                ? new io.geopath3d.action.ActionMotionChecker(world, profile)
                : new ProfileMotionChecker(world, new ContinuousCollisionDetector(), profile, policy, 0);
        this.validator = new PathValidator(world, new ContinuousCollisionDetector(), policy);
    }

    public Vector3 start() { return start; }
    public Vector3 goal() { return goal; }

    /** Returns a copy of this request with a different goal (same profile/snapshot/grid/budget). */
    public PlannerRequest withGoal(Vector3 newGoal) {
        if (newGoal == null) throw new IllegalArgumentException("newGoal required");
        return new PlannerRequest(start, newGoal, profile, snapshot, grid, algorithm, budget, cancellation, policy, useOctile);
    }
    public MovementProfile profile() { return profile; }
    public EnvironmentSnapshot snapshot() { return snapshot; }
    public GridSpec grid() { return grid; }
    public SearchAlgorithm algorithm() { return algorithm; }
    public SearchBudget budget() { return budget; }
    public CancellationToken cancellation() { return cancellation; }
    public boolean useOctile() { return useOctile; }
    public PathValidator validator() { return validator; }
    public io.geopath3d.validation.MotionChecker checker() { return checker; }

    public SearchContext newContext() {
        return new SearchContext(budget, cancellation, profile, snapshot, new io.geopath3d.planning.GridNeighborGenerator(grid), checker);
    }
}
