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
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalResolver;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.ResolvedGoal;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.Action;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Unified public entry point. Stable facade over the planning stack. Callers supply a move
 * profile and an immutable environment snapshot; the same instance is reentrant and safe for
 * concurrent queries because all search state lives per-query in SearchContext.
 */
public final class GeoPath3D {
    private final ContactPolicy policy;
    private final AtomicLong planIds = new AtomicLong();

    private static final Capabilities CAPABILITIES = new Capabilities(
            ProtocolVersion.VERSION,
            EnumSet.allOf(io.geopath3d.api.goal.GoalType.class),
            EnumSet.of(MovementMode.WALK, MovementMode.STEP_UP, MovementMode.STEP_DOWN,
                    MovementMode.JUMP, MovementMode.FALL, MovementMode.WAIT,
                    MovementMode.STOP, MovementMode.LOOK_AT),
            EnumSet.allOf(ActionKind.class),
            Set.of("PATH", "TIMED_ACTION_PATH", "SIPP_ACTION_PATH", "GOAL_RESOLUTION"),
            new Capabilities.Limits(20000, 200, 600, 0.003, 16, 10000, 4096, 1024, 4.5, 1.62),
            "ground_per_tick_discrete (WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT); SPRINT/SNEAK/SWIM/CLIMB unsupported",
            "constant_velocity/bounded_acceleration/UNKNOWN with error inflation; expired=UNKNOWN",
            Set.of("chunk_state", "collision_shapes", "surface_properties", "environment_version",
                    "chunk_version", "chunk_lifecycle_version", "world_identity", "dimension",
                    "change_history", "player_state", "entity_observations", "session_tick"));

    public GeoPath3D() { this(ContactPolicy.ALLOW_TOUCHING); }
    public GeoPath3D(ContactPolicy policy) { this.policy = policy; }

    public PlannerRequestBuilder request() { return new PlannerRequestBuilder(policy); }

    /** Capability report for integration adapters (contract §12). */
    public Capabilities capabilities() { return CAPABILITIES; }

    /** Resolves a precise GoalSpec into standable candidates (contract §11). */
    public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
        return new GoalResolver(policy).resolve(spec, ctx);
    }

    /** Plans and wraps the result in the unified adapter envelope (contract §13). */
    public PlanOutput planOutput(PlannerRequest request) {
        if (request == null) throw new IllegalArgumentException("request required");
        PathResult result = plan(request);
        return toOutput(planIds.incrementAndGet(), 0L, result, null, request.snapshot().revision());
    }

    /**
     * Resolves a precise goal first, then plans to the best resolved feet position. Refused goal
     * resolution is reported as an explicit PlanOutput without planning.
     */
    public PlanOutput planOutput(PlannerRequest request, GoalSpec spec, GoalContext ctx, long requestId) {
        if (request == null || spec == null || ctx == null) throw new IllegalArgumentException("request, spec and context required");
        GoalResolution resolution = resolveGoal(spec, ctx);
        long planId = planIds.incrementAndGet();
        if (!resolution.resolved()) {
            PlanStatus status = switch (resolution.status()) {
                case UNREACHABLE -> PlanStatus.UNREACHABLE;
                case GOAL_BLOCKED -> PlanStatus.GOAL_BLOCKED;
                case UNLOADED -> PlanStatus.STALE;
                case UNSUPPORTED -> PlanStatus.UNSUPPORTED;
                case UNKNOWN_ENTITY -> PlanStatus.UNREACHABLE;
                case RESOLVED -> PlanStatus.INTERNAL_ERROR;
            };
            List<String> diagnostics = new ArrayList<>(resolution.diagnostics());
            diagnostics.add("goal resolution status=" + resolution.status());
            return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, status, null, List.of(), null, null,
                    null, List.of(), null, request.snapshot().revision(), null, -1L, null, diagnostics);
        }
        ResolvedGoal goal = resolution.best();
        PlannerRequest withGoal = request.withGoal(goal.feetPosition());
        PathResult result = plan(withGoal);
        return toOutput(planId, requestId, result, goal, request.snapshot().revision());
    }

    private static PlanOutput toOutput(long planId, long requestId, PathResult result, ResolvedGoal goal,
                                       long environmentVersion) {
        PlanStatus status = mapStatus(result.status());
        List<PlanOutput.Precondition> preconditions = new ArrayList<>();
        if (goal != null) preconditions.add(new PlanOutput.Precondition("goal_resolved",
                "feet=" + goal.feetPosition() + " tolH=" + goal.horizontalTolerance(), true));
        boolean startOk = result.status() != PathStatus.START_BLOCKED;
        preconditions.add(new PlanOutput.Precondition("start_standable", "start is not blocked", startOk));
        List<Action> actions = new ArrayList<>();
        if (result.path() != null) {
            for (io.geopath3d.path.PathSegment seg : result.path().segments()) {
                if (seg.hasAction()) actions.add(seg.action());
            }
        }
        io.geopath3d.action.ActionTrajectory trajectory = null;
        if (!actions.isEmpty()) trajectory = actions.get(0).trajectory();
        PlanOutput.ExpectedMotionState expected = null;
        if (result.path() != null) {
            io.geopath3d.math.Vector3 end = result.path().goal();
            float yaw = goal != null && !Float.isNaN(goal.yawDegrees()) ? goal.yawDegrees() : Float.NaN;
            expected = new PlanOutput.ExpectedMotionState(end, io.geopath3d.math.Vector3.ZERO, true, yaw);
        }
        return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, status, result.path(),
                actions, null, trajectory, goal, preconditions, expected, environmentVersion, null, -1L,
                result.statistics(), result.diagnostics());
    }

    private static PlanStatus mapStatus(PathStatus status) {
        return switch (status) {
            case SUCCESS -> PlanStatus.SUCCESS;
            case PARTIAL -> PlanStatus.PARTIAL;
            case NO_PATH -> PlanStatus.NO_PATH;
            case START_BLOCKED -> PlanStatus.START_BLOCKED;
            case GOAL_BLOCKED -> PlanStatus.GOAL_BLOCKED;
            case INVALID_INPUT -> PlanStatus.INVALID_INPUT;
            case CANCELLED -> PlanStatus.CANCELLED;
            case BUDGET_EXCEEDED -> PlanStatus.BUDGET_EXCEEDED;
            case INTERNAL_ERROR -> PlanStatus.INTERNAL_ERROR;
        };
    }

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
