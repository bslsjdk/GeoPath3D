package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;

/** Fluent builder for PlannerRequest. */
public final class PlannerRequestBuilder {
    private final ContactPolicy policy;
    private Vector3 start, goal;
    private MovementProfile profile;
    private EnvironmentSnapshot snapshot;
    private GridSpec grid;
    private SearchAlgorithm algorithm = SearchAlgorithm.AUTO;
    private SearchBudget budget = SearchBudget.unlimited();
    private CancellationToken cancellation = new CancellationToken();
    private boolean useOctile = true;
    private MovementMode mode = MovementMode.WALK;

    PlannerRequestBuilder(ContactPolicy policy) { this.policy = policy; }

    public PlannerRequestBuilder start(Vector3 v) { this.start = v; return this; }
    public PlannerRequestBuilder goal(Vector3 v) { this.goal = v; return this; }
    public PlannerRequestBuilder profile(MovementProfile p) { this.profile = p; return this; }
    public PlannerRequestBuilder environment(EnvironmentSnapshot s) { this.snapshot = s; return this; }
    public PlannerRequestBuilder grid(GridSpec g) { this.grid = g; return this; }
    public PlannerRequestBuilder algorithm(SearchAlgorithm a) { this.algorithm = a; return this; }
    public PlannerRequestBuilder budget(SearchBudget b) { this.budget = b; return this; }
    public PlannerRequestBuilder cancellation(CancellationToken c) { this.cancellation = c; return this; }
    public PlannerRequestBuilder useOctile(boolean v) { this.useOctile = v; return this; }
    /**
     * PHASE-41: movement mode for the planned actions (WALK default, SPRINT, SNEAK). Unsupported
     * modes or a non-WALK mode without a profile with motion parameters are rejected at build().
     */
    public PlannerRequestBuilder mode(MovementMode m) {
        if (m == null) throw new IllegalArgumentException("movement mode required");
        this.mode = m;
        return this;
    }

    public PlannerRequest build() {
        if (grid == null && snapshot != null) {
            io.geopath3d.geometry.AABB wb = snapshot.worldBounds();
            grid = GridSpec.uniform(new Vector3(0, 0, 0), 0.5, wb);
        }
        return new PlannerRequest(start, goal, profile, snapshot, grid, algorithm, budget, cancellation, policy,
                useOctile, mode);
    }
}
