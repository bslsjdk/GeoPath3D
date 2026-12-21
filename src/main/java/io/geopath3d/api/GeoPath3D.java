package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;

/**
 * Unified public entry point. Stable facade over the planning stack. Callers supply a move
 * profile and an immutable environment snapshot; the same instance is reentrant and safe for
 * concurrent queries because all search state lives per-query in SearchContext.
 */
public final class GeoPath3D {
    private final ContactPolicy policy;

    public GeoPath3D() { this(ContactPolicy.ALLOW_TOUCHING); }
    public GeoPath3D(ContactPolicy policy) { this.policy = policy; }

    public PlannerRequestBuilder request() { return new PlannerRequestBuilder(policy); }

    /** Direct-path fast check only. */
    public PathResult direct(PlannerRequest request) {
        SearchContext ctx = request.newContext();
        DirectPathPlanner planner = new DirectPathPlanner();
        return planner.plan(ctx, request.start(), request.goal());
    }

    /** Full grid search with automatic direct-path fast path. */
    public PathResult plan(PlannerRequest request) {
        SearchContext ctx = request.newContext();
        GridSearchPlanner planner = new GridSearchPlanner(request.algorithm(), request.grid(), request.useOctile());
        return planner.plan(ctx, request.start(), request.goal(), request.validator());
    }

    /** Independent revalidation of a path against an environment snapshot. */
    public boolean validate(Path path, EnvironmentSnapshot snapshot) {
        if (path.environmentRevision() != snapshot.revision()) return false;
        PathValidator validator = new PathValidator(new CollisionWorld(snapshot), new ContinuousCollisionDetector(), policy);
        return validator.validate(path).valid();
    }

    public ContactPolicy policy() { return policy; }
}
