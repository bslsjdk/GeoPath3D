package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.TemporalEnvironmentSnapshot;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.dynamic.DynamicObstacle;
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

    // ---- PHASE-10/11: temporal (static + dynamic) validation, official main-chain API ----

    /** Temporal validation result: VALIDATED / INVALID / UNSUPPORTED. */
    public static final class TemporalValidation {
        private final String status;
        private final String reason;
        private TemporalValidation(String s, String r) { status=s; reason=r; }
        public String status() { return status; }
        public String reason() { return reason; }
        public boolean validated() { return "VALIDATED".equals(status); }
    }

    /**
     * Validate a trajectory against a temporal environment using the SAME VelocityProfile used
     * to generate it. Static check uses the REAL trajectory geometry (not just sourcePath);
     * dynamic check uses spatial+temporal broad phase and explicit motion segments.
     */
    public TemporalValidation validateTemporal(Trajectory traj, TemporalEnvironmentSnapshot env,
                                               Shape3D agentShape, double safetyClearance,
                                               VelocityProfile vp, double t0, double t1) {
        if (traj == null || env == null || agentShape == null || vp == null) throw new IllegalArgumentException("arguments required");
        if (t0 < env.validFrom() || t1 > env.validTo())
            return new TemporalValidation("UNSUPPORTED", "query outside prediction window");
        if (traj.sourcePath() != null && traj.sourcePath().environmentRevision() != env.staticEnvironment().revision())
            return new TemporalValidation("INVALID", "trajectory revision mismatch");
        io.geopath3d.geometry.AABB swept = TemporalEnvironmentSnapshot.sweptBoundsOf(
                traj, agentShape, safetyClearance, t0, t1);
        if (swept == null) return new TemporalValidation("UNSUPPORTED",
                "agent shape cannot be conservatively bounded for broad phase");
        // PHASE-12: static environment validated on the REAL curve via the same CCD used for
        // dynamic obstacles (static = zero-velocity obstacle). No endpoint-line shortcut.
        java.util.List<DynamicObstacle> allObstacles = new java.util.ArrayList<>();
        for (io.geopath3d.environment.CollisionObject co : env.staticEnvironment().objects()) {
            allObstacles.add(new io.geopath3d.dynamic.StaticAsDynamic(co.id(), co.shape(),
                    co.transform(), t0, t1));
        }
        TrajectoryValidator tv = new TrajectoryValidator(vp, agentShape, safetyClearance, policy);
        // static obstacles: full set (narrow phase on real curve)
        var sr = tv.validate(traj, allObstacles, t0, t1);
        if (sr.status().equals("UNSUPPORTED")) return new TemporalValidation("UNSUPPORTED", "static: " + sr.reason());
        if (!sr.valid()) return new TemporalValidation("INVALID", "static collision on real trajectory: " + sr.reason());
        // Dynamic validation with spatial+temporal broad phase.
        var r = tv.validate(traj, env.candidatesOver(swept, t0, t1), t0, t1);
        return new TemporalValidation(r.status(), r.reason());
    }

    /** Generate and fully validate in one call - callers need not guess which steps to run. */
    public TemporalValidation generateAndValidateTemporal(Path path, TemporalEnvironmentSnapshot env,
                                                          Shape3D agentShape, double safetyClearance,
                                                          VelocityProfile vp, double startTime,
                                                          MotionStateResolver resolver) {
        var gen = new TrajectoryGenerator(vp, policy, resolver).generate(path, env.staticEnvironment(), startTime);
        if (!"GENERATED".equals(gen.status()))
            return new TemporalValidation(gen.status(), "generation: " + gen.reason());
        return validateTemporal(gen.trajectory(), env, agentShape, safetyClearance, vp,
                startTime, gen.trajectory().endTime());
    }

    public TrajectoryGenerator.GenResult generateTemporal(Path path, TemporalEnvironmentSnapshot env,
                                                          VelocityProfile vp, MotionStateResolver resolver) {
        return new TrajectoryGenerator(vp, policy, resolver).generate(path, env.staticEnvironment());
    }

    public ContactPolicy policy() { return policy; }
}
