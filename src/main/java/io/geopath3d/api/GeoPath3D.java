package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.TemporalEnvironmentSnapshot;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.trajectory.*;
import io.geopath3d.motion.MotionState;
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

    // ---- PHASE-10: temporal (static + dynamic) validation, official main-chain API ----

    /** Full temporal validation result: VALIDATED / INVALID / UNSUPPORTED. */
    public static final class TemporalValidation {
        private final String status;
        private final String reason;
        private TemporalValidation(String s, String r) { status=s; reason=r; }
        public String status() { return status; }
        public String reason() { return reason; }
        public boolean validated() { return "VALIDATED".equals(status); }
    }

    /**
     * Validate a trajectory against a temporal environment: static collision, then dynamic CCD
     * over the prediction window using the real agent shape. Unsupported cases propagate up.
     */
    public TemporalValidation validateTemporal(Trajectory traj, TemporalEnvironmentSnapshot env,
                                               Shape3D agentShape, double safetyClearance,
                                               double t0, double t1) {
        if (traj == null || env == null || agentShape == null) throw new IllegalArgumentException("arguments required");
        if (t0 < env.validFrom() || t1 > env.validTo()) {
            return new TemporalValidation("UNSUPPORTED", "query outside prediction window");
        }
        // static validation on the actual static environment
        PathValidator sv = new PathValidator(new CollisionWorld(env.staticEnvironment()),
                new ContinuousCollisionDetector(), policy);
        // trajectory positions as a path (geometry-only static check)
        Path geom = traj.sourcePath();
        if (geom != null) {
            if (geom.environmentRevision() != env.staticEnvironment().revision())
                return new TemporalValidation("INVALID", "trajectory revision mismatch");
            if (!sv.validate(geom).valid())
                return new TemporalValidation("INVALID", "static collision");
        }
        // dynamic validation with broad-phase candidates
        TrajectoryValidator tv = new TrajectoryValidator(VelocityProfile.defaults(), agentShape, safetyClearance);
        var r = tv.validate(traj, env.candidatesOver(t0, t1), t0, t1);
        return new TemporalValidation(r.status(), r.reason());
    }

    /** Generate a trajectory with a real motion-state resolver (no fabricated GROUNDED). */
    public TrajectoryGenerator.GenResult generateTemporal(Path path, TemporalEnvironmentSnapshot env,
                                                          VelocityProfile vp, MotionStateResolver resolver) {
        return new TrajectoryGenerator(vp, policy, resolver).generate(path, env.staticEnvironment());
    }

    public ContactPolicy policy() { return policy; }
}
