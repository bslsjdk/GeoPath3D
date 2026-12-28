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
    private final MovementMode mode;
    private final PathValidator validator;
    private final io.geopath3d.validation.MotionChecker checker;

    PlannerRequest(Vector3 start, Vector3 goal, MovementProfile profile, EnvironmentSnapshot snapshot,
                   GridSpec grid, SearchAlgorithm algorithm, SearchBudget budget, CancellationToken cancellation,
                   ContactPolicy policy, boolean useOctile) {
        this(start, goal, profile, snapshot, grid, algorithm, budget, cancellation, policy, useOctile,
                MovementMode.WALK);
    }

    PlannerRequest(Vector3 start, Vector3 goal, MovementProfile profile, EnvironmentSnapshot snapshot,
                   GridSpec grid, SearchAlgorithm algorithm, SearchBudget budget, CancellationToken cancellation,
                   ContactPolicy policy, boolean useOctile, MovementMode mode) {
        if (start == null || goal == null || profile == null || snapshot == null || grid == null
                || algorithm == null || budget == null || cancellation == null || policy == null
                || mode == null) {
            throw new IllegalArgumentException("all request fields required");
        }
        if (mode != MovementMode.WALK && mode != MovementMode.SPRINT && mode != MovementMode.SNEAK)
            throw new IllegalArgumentException("unsupported request movement mode: " + mode
                    + " (facade planning supports WALK/SPRINT/SNEAK)");
        if (mode != MovementMode.WALK && profile.motion() == null)
            throw new IllegalArgumentException("movement mode " + mode
                    + " requires a profile with motion parameters");
        this.start = start; this.goal = goal; this.profile = profile; this.snapshot = snapshot;
        this.grid = grid; this.algorithm = algorithm; this.budget = budget;
        this.cancellation = cancellation; this.policy = policy; this.useOctile = useOctile;
        this.mode = mode;
        CollisionWorld world = new CollisionWorld(snapshot);
        // PHASE-21: a profile with per-tick motion parameters uses the unified action model for
        // edge checks (WALK/STEP_UP/STEP_DOWN/JUMP/FALL); earlier profiles keep the straight-line
        // checker unchanged. PHASE-41: the request movement mode selects the action generator
        // mode (WALK/SPRINT/SNEAK); WALK is the default and keeps earlier behaviour.
        this.checker = profile.motion() != null
                ? new io.geopath3d.action.ActionMotionChecker(world, profile, true, mode)
                : new ProfileMotionChecker(world, new ContinuousCollisionDetector(), profile, policy, 0);
        this.validator = new PathValidator(world, new ContinuousCollisionDetector(), policy);
    }

    public Vector3 start() { return start; }
    public Vector3 goal() { return goal; }

    /** Returns a copy of this request with a different goal (same profile/snapshot/grid/budget). */
    public PlannerRequest withGoal(Vector3 newGoal) {
        if (newGoal == null) throw new IllegalArgumentException("newGoal required");
        return new PlannerRequest(start, newGoal, profile, snapshot, grid, algorithm, budget, cancellation, policy, useOctile, mode);
    }
    public MovementProfile profile() { return profile; }
    public EnvironmentSnapshot snapshot() { return snapshot; }
    public GridSpec grid() { return grid; }
    public SearchAlgorithm algorithm() { return algorithm; }
    public SearchBudget budget() { return budget; }
    public CancellationToken cancellation() { return cancellation; }
    public boolean useOctile() { return useOctile; }
    /** PHASE-41: movement mode used to generate action edges (WALK/SPRINT/SNEAK; default WALK). */
    public MovementMode mode() { return mode; }
    public PathValidator validator() { return validator; }
    public io.geopath3d.validation.MotionChecker checker() { return checker; }

    public SearchContext newContext() {
        return new SearchContext(budget, cancellation, profile, snapshot, new io.geopath3d.planning.GridNeighborGenerator(grid), checker);
    }
}
