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
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.api.extension.PlanningExtension;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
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
                    MovementMode.STOP, MovementMode.LOOK_AT, MovementMode.SPRINT, MovementMode.SNEAK),
            EnumSet.allOf(ActionKind.class),
            Set.of("PATH", "TIMED_ACTION_PATH", "SIPP_ACTION_PATH", "GOAL_RESOLUTION",
                    "PROGRAM_COMPILE", "INTERACTION_PLACE", "INTERACTION_BREAK",
                    "INTERACTION_CONTAINER", "INTERACTION_ENTITY"),
            new Capabilities.Limits(20000, 200, 600, 0.003, 16, 10000, 4096, 1_000_000L, 1024, 4.5, 1.62),
            "ground_per_tick_discrete (WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT/SPRINT/SNEAK); SWIM/CLIMB unsupported",
            "constant_velocity/bounded_acceleration/UNKNOWN with error inflation; expired=UNKNOWN",
            Set.of("chunk_state", "collision_shapes", "surface_properties", "environment_version",
                    "chunk_version", "chunk_lifecycle_version", "world_identity", "dimension",
                    "change_history", "player_state", "entity_observations", "session_tick"));

    /**
     * Explicit capability matrix (supported/unverified/unsupported with reasons) for adapter
     * preflight. Built-in matrix only; extension-declared modes require their own evidence.
     */
    public CapabilityMatrix capabilityMatrix() { return CapabilityMatrix.engine(); }

    /** PHASE-39: registered planning extensions (empty for the built-in engine). */
    private final List<PlanningExtension> extensions;
    private final Capabilities capabilities;

    public GeoPath3D() { this(ContactPolicy.ALLOW_TOUCHING, List.of()); }
    public GeoPath3D(ContactPolicy policy) { this(policy, List.of()); }

    /**
     * PHASE-39 (stage 7): constructs an engine facade with registered planning extensions. The
     * extensions are validated (non-null, unique non-blank ids, non-null declarations) and
     * consulted in registration order; the built-in behaviour is unchanged when the list is empty.
     */
    public GeoPath3D(ContactPolicy policy, List<PlanningExtension> extensions) {
        if (policy == null) throw new IllegalArgumentException("policy required");
        if (extensions == null) throw new IllegalArgumentException("extensions required");
        Map<String, PlanningExtension> byId = new LinkedHashMap<>();
        for (PlanningExtension ext : extensions) {
            if (ext == null) throw new IllegalArgumentException("extension must not be null");
            String id = ext.id();
            if (id == null || id.isBlank()) throw new IllegalArgumentException("extension id required");
            if (byId.put(id, ext) != null) throw new IllegalArgumentException("duplicate extension id: " + id);
            checkDeclared(ext.goalTypes(), id, "goalTypes");
            checkDeclared(ext.movementModes(), id, "movementModes");
            checkDeclared(ext.actionKinds(), id, "actionKinds");
            checkDeclared(ext.planKinds(), id, "planKinds");
        }
        this.policy = policy;
        this.extensions = List.copyOf(extensions);
        this.capabilities = buildCapabilities(this.extensions);
    }

    /** Convenience factory: engine with extensions and the default contact policy. */
    public static GeoPath3D withExtensions(PlanningExtension... extensions) {
        return withExtensions(ContactPolicy.ALLOW_TOUCHING, extensions);
    }

    /** Convenience factory: engine with extensions and an explicit contact policy. */
    public static GeoPath3D withExtensions(ContactPolicy policy, PlanningExtension... extensions) {
        if (extensions == null) throw new IllegalArgumentException("extensions required");
        return new GeoPath3D(policy, Arrays.asList(extensions));
    }

    private static <T> void checkDeclared(Set<T> declared, String id, String field) {
        if (declared == null)
            throw new IllegalArgumentException("extension " + id + " declared null " + field);
        for (T value : declared)
            if (value == null)
                throw new IllegalArgumentException("extension " + id + " declared null element in " + field);
    }

    private static Capabilities buildCapabilities(List<PlanningExtension> extensions) {
        if (extensions.isEmpty()) return CAPABILITIES;
        EnumSet<GoalType> goalTypes = EnumSet.noneOf(GoalType.class);
        goalTypes.addAll(CAPABILITIES.supportedGoalTypes());
        EnumSet<MovementMode> modes = EnumSet.noneOf(MovementMode.class);
        modes.addAll(CAPABILITIES.supportedMovementModes());
        EnumSet<ActionKind> actions = EnumSet.noneOf(ActionKind.class);
        actions.addAll(CAPABILITIES.supportedActions());
        LinkedHashSet<String> planKinds = new LinkedHashSet<>(CAPABILITIES.supportedPlanKinds());
        StringBuilder model = new StringBuilder(CAPABILITIES.motionModel());
        for (PlanningExtension ext : extensions) {
            goalTypes.addAll(ext.goalTypes());
            modes.addAll(ext.movementModes());
            actions.addAll(ext.actionKinds());
            planKinds.addAll(ext.planKinds());
            model.append("; extension ").append(ext.id()).append(':').append(ext.version());
        }
        return new Capabilities(CAPABILITIES.protocolVersion(), goalTypes, modes, actions, planKinds,
                CAPABILITIES.limits(), model.toString(), CAPABILITIES.dynamicEntityModel(),
                CAPABILITIES.worldStateRequirements());
    }

    /** PHASE-39: registered planning extensions in registration order (immutable). */
    public List<PlanningExtension> extensions() { return extensions; }

    public PlannerRequestBuilder request() { return new PlannerRequestBuilder(policy); }

    /** Capability report for integration adapters (contract §12); includes extension declarations. */
    public Capabilities capabilities() { return capabilities; }

    /**
     * Resolves a precise GoalSpec into standable candidates (contract §11). Extensions that
     * declare the spec's goal type are consulted first in registration order; when none of them
     * returns a resolution the built-in resolver runs; if the built-in result is UNSUPPORTED the
     * remaining (undeclared) extensions are tried as a fallback.
     */
    public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
        if (spec == null || ctx == null) throw new IllegalArgumentException("spec and context required");
        if (!extensions.isEmpty()) {
            GoalType type = spec.type();
            boolean[] tried = new boolean[extensions.size()];
            for (int i = 0; i < extensions.size(); i++) {
                PlanningExtension ext = extensions.get(i);
                if (!ext.goalTypes().contains(type)) continue;
                tried[i] = true;
                GoalResolution r = resolveWithExtension(ext, spec, ctx);
                if (r != null) return r;
            }
            GoalResolution builtin = new GoalResolver(policy).resolve(spec, ctx);
            if (builtin.resolved() || builtin.status() != GoalResolution.Status.UNSUPPORTED) return builtin;
            for (int i = 0; i < extensions.size(); i++) {
                if (tried[i]) continue;
                GoalResolution r = resolveWithExtension(extensions.get(i), spec, ctx);
                if (r != null) return r;
            }
            return builtin;
        }
        return new GoalResolver(policy).resolve(spec, ctx);
    }

    private static GoalResolution resolveWithExtension(PlanningExtension ext, GoalSpec spec, GoalContext ctx) {
        GoalResolution resolution = ext.resolveGoal(spec, ctx);
        if (resolution == null) return null;
        if (resolution.type() != spec.type())
            throw new IllegalArgumentException("extension " + ext.id() + " returned resolution for "
                    + resolution.type() + " but the spec is " + spec.type());
        return resolution;
    }

    /** Plans and wraps the result in the unified adapter envelope (contract §13). */
    public PlanOutput planOutput(PlannerRequest request) {
        return planOutput(request, 0L, null, null, -1L);
    }

    /**
     * Plans and wraps the result, filling the execution-gate fields: the caller supplies the
     * real {@link RegionVersion} of the snapshot and (for timed action plans) the
     * {@link TimedPath}. {@code validUntilTick < 0} with a timed path defaults to
     * {@code planStartTick + limits.maxScheduleLeadTicks()}. {@code environmentVersion} is the
     * plan's snapshot content revision ({@code path.environmentRevision()}); the live token
     * {@code regionVersion} is carried separately and only its reliability is gated here.
     */
    public PlanOutput planOutput(PlannerRequest request, long requestId, RegionVersion regionVersion,
                                 TimedPath timedPath, long validUntilTick) {
        if (request == null) throw new IllegalArgumentException("request required");
        PathResult result = plan(request);
        return toOutput(planIds.incrementAndGet(), requestId, result, null, request.snapshot().revision(),
                regionVersion, timedPath, validUntilTick);
    }

    /**
     * Resolves a precise goal first, then plans to the best resolved feet position. Refused goal
     * resolution is reported as an explicit PlanOutput without planning.
     */
    public PlanOutput planOutput(PlannerRequest request, GoalSpec spec, GoalContext ctx, long requestId) {
        return planOutput(request, spec, ctx, requestId, null, null, -1L);
    }

    /** Goal-resolution planning with execution-gate fields (see the non-goal overload). */
    public PlanOutput planOutput(PlannerRequest request, GoalSpec spec, GoalContext ctx, long requestId,
                                 RegionVersion regionVersion, TimedPath timedPath, long validUntilTick) {
        if (request == null || spec == null || ctx == null)
            throw new IllegalArgumentException("request, spec and context required");
        long planId = planIds.incrementAndGet();
        if (ctx.snapshot().revision() != request.snapshot().revision()) {
            return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, PlanStatus.STALE, null,
                    List.of(), null, null, null, List.of(), null, request.snapshot().revision(),
                    regionVersion, -1L, null,
                    List.of("goal context snapshot revision " + ctx.snapshot().revision()
                            + " does not match request snapshot revision " + request.snapshot().revision()));
        }
        GoalResolution resolution = resolveGoal(spec, ctx);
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
                    null, List.of(), null, request.snapshot().revision(), regionVersion, -1L, null, diagnostics);
        }
        ResolvedGoal goal = resolution.best();
        PlannerRequest withGoal = request.withGoal(goal.feetPosition());
        PathResult result = plan(withGoal);
        return toOutput(planId, requestId, result, goal, request.snapshot().revision(),
                regionVersion, timedPath, validUntilTick);
    }

    /**
     * PHASE-41: runs a plan kind provided by a registered {@link PlanningExtension}. Extensions
     * declaring {@code planKind} are consulted in registration order; a null result falls
     * through to the next one. When no extension handles the kind the result is an explicit
     * UNSUPPORTED PlanOutput (never a fabricated path). The returned path is independently
     * revalidated against the request snapshot/profile and must match the snapshot revision;
     * invalid results become INTERNAL_ERROR.
     */
    public PlanOutput planOutput(String planKind, PlannerRequest request, long requestId) {
        return planOutput(planKind, request, requestId, null, null, -1L);
    }

    /** Extension plan-kind execution with execution-gate fields (see the planOutput overloads). */
    public PlanOutput planOutput(String planKind, PlannerRequest request, long requestId,
                                 RegionVersion regionVersion, TimedPath timedPath, long validUntilTick) {
        if (planKind == null || planKind.isBlank()) throw new IllegalArgumentException("planKind required");
        if (request == null) throw new IllegalArgumentException("request required");
        return extensionPlan(planIds.incrementAndGet(), planKind, request, requestId, null,
                regionVersion, timedPath, validUntilTick);
    }

    /** Extension plan-kind execution combined with extension-aware goal resolution. */
    public PlanOutput planOutput(String planKind, PlannerRequest request, GoalSpec spec, GoalContext ctx,
                                 long requestId) {
        return planOutput(planKind, request, spec, ctx, requestId, null, null, -1L);
    }

    /** Extension plan-kind execution combined with goal resolution and execution-gate fields. */
    public PlanOutput planOutput(String planKind, PlannerRequest request, GoalSpec spec, GoalContext ctx,
                                 long requestId, RegionVersion regionVersion, TimedPath timedPath,
                                 long validUntilTick) {
        if (planKind == null || planKind.isBlank()) throw new IllegalArgumentException("planKind required");
        if (request == null || spec == null || ctx == null)
            throw new IllegalArgumentException("request, spec and context required");
        long planId = planIds.incrementAndGet();
        if (ctx.snapshot().revision() != request.snapshot().revision()) {
            return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, PlanStatus.STALE, null,
                    List.of(), null, null, null, List.of(), null, request.snapshot().revision(),
                    regionVersion, -1L, null,
                    List.of("goal context snapshot revision " + ctx.snapshot().revision()
                            + " does not match request snapshot revision " + request.snapshot().revision()));
        }
        GoalResolution resolution = resolveGoal(spec, ctx);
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
                    null, List.of(), null, request.snapshot().revision(), regionVersion, -1L, null, diagnostics);
        }
        ResolvedGoal goal = resolution.best();
        return extensionPlan(planId, planKind, request.withGoal(goal.feetPosition()), requestId, goal,
                regionVersion, timedPath, validUntilTick);
    }

    private PlanOutput extensionPlan(long planId, String planKind, PlannerRequest request, long requestId,
                                     ResolvedGoal goal, RegionVersion regionVersion, TimedPath timedPath,
                                     long validUntilTick) {
        boolean declared = false;
        for (PlanningExtension ext : extensions) {
            if (!ext.planKinds().contains(planKind)) continue;
            declared = true;
            PathResult result = ext.plan(planKind, request);
            if (result == null) continue;
            PathResult checked = revalidateExtensionResult(result, request, ext.id());
            return toOutput(planId, requestId, checked, goal, request.snapshot().revision(),
                    regionVersion, timedPath, validUntilTick);
        }
        List<String> diagnostics = List.of(declared
                ? "extension(s) declared plan kind " + planKind + " but none handled the request"
                : "unsupported plan kind: " + planKind);
        return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, PlanStatus.UNSUPPORTED, null,
                List.of(), null, null, null, List.of(), null, request.snapshot().revision(), regionVersion,
                -1L, null, diagnostics);
    }

    private static PathResult revalidateExtensionResult(PathResult result, PlannerRequest request, String extId) {
        if (!result.success()) return result;
        List<String> diagnostics = new ArrayList<>(result.diagnostics());
        Path path = result.path();
        if (path == null || path.validationStatus() != Path.ValidationStatus.VALID) {
            diagnostics.add("extension " + extId + " returned a success result without a validated path");
            return PathResult.failure(PathStatus.INTERNAL_ERROR, result.partialPath(), result.statistics(),
                    result.environmentRevision(), diagnostics);
        }
        if (path.environmentRevision() != request.snapshot().revision()) {
            diagnostics.add("extension " + extId + " path environmentRevision " + path.environmentRevision()
                    + " does not match request snapshot revision " + request.snapshot().revision());
            return PathResult.failure(PathStatus.INTERNAL_ERROR, result.partialPath(), result.statistics(),
                    result.environmentRevision(), diagnostics);
        }
        var validation = request.validator().validate(path);
        if (!validation.valid()) {
            diagnostics.add("extension " + extId + " path failed independent revalidation: "
                    + validation.failures());
            return PathResult.failure(PathStatus.INTERNAL_ERROR, result.partialPath(), result.statistics(),
                    result.environmentRevision(), diagnostics);
        }
        return result;
    }

    /**
     * Wraps a {@link TemporalActionPlanner.Result} (path + timed schedule) into the adapter
     * envelope. A successful but unvalidated path is reported as INTERNAL_ERROR, never as
     * executable.
     */
    public PlanOutput planOutput(TemporalActionPlanner.Result result, long requestId,
                                 RegionVersion regionVersion, long validUntilTick) {
        if (result == null) throw new IllegalArgumentException("result required");
        long planId = planIds.incrementAndGet();
        Path path = result.path();
        TimedPath timedPath = result.timedPath();
        long envVersion = path != null ? path.environmentRevision()
                : (regionVersion != null ? regionVersion.environmentVersion() : -1L);
        List<String> diagnostics = new ArrayList<>();
        if (result.reason() != null && !result.reason().isBlank()) diagnostics.add(result.reason());
        PlanStatus status;
        if (result.success()) {
            if (path == null) {
                status = PlanStatus.INTERNAL_ERROR;
                diagnostics.add("successful temporal result without a path");
            } else if (path.validationStatus() == Path.ValidationStatus.VALID) {
                status = PlanStatus.SUCCESS;
            } else {
                status = PlanStatus.INTERNAL_ERROR;
                diagnostics.add("successful temporal result has path validationStatus=" + path.validationStatus());
            }
        } else {
            String reason = result.reason() == null ? "" : result.reason().toLowerCase(java.util.Locale.ROOT);
            if (reason.contains("cancel")) status = PlanStatus.CANCELLED;
            else if (reason.contains("budget") || reason.contains("expansion") || reason.contains("limit"))
                status = PlanStatus.BUDGET_EXCEEDED;
            else status = PlanStatus.NO_PATH;
        }
        long until = validUntilTick;
        if (until < 0 && timedPath != null) {
            until = timedPath.planStartTick() + CAPABILITIES.limits().maxScheduleLeadTicks();
        }
        List<Action> actions = extractActions(path);
        ActionTrajectory trajectory = actions.isEmpty() ? null : actions.get(0).trajectory();
        PlanOutput.ExpectedMotionState expected = expectedState(path, null);
        List<PlanOutput.Precondition> preconditions = new ArrayList<>();
        if (timedPath != null) {
            preconditions.add(new PlanOutput.Precondition("timed_path",
                    "planStartTick=" + timedPath.planStartTick() + " arrivalTick=" + timedPath.arrivalTick()
                            + " dynamicRevision=" + timedPath.dynamicRevision(), status == PlanStatus.SUCCESS));
        }
        if (regionVersion != null) {
            preconditions.add(new PlanOutput.Precondition("region_version",
                    "reliable=" + regionVersion.reliable() + " chunks=" + regionVersion.chunkCount()
                            + " envVersion=" + regionVersion.environmentVersion(),
                    regionVersion.reliable()));
            if (!regionVersion.reliable() && status == PlanStatus.SUCCESS) {
                status = PlanStatus.STALE;
                diagnostics.add("regionVersion is not reliable (conservative STALE)");
            }
        }
        if (timedPath != null && path != null && timedPath.path().environmentRevision() != path.environmentRevision()) {
            status = PlanStatus.STALE;
            diagnostics.add("timedPath environmentRevision " + timedPath.path().environmentRevision()
                    + " does not match path environmentRevision " + path.environmentRevision());
        }
        return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, status, path, actions, timedPath,
                trajectory, null, preconditions, expected, envVersion, regionVersion, until, null, diagnostics);
    }

    private static PlanOutput toOutput(long planId, long requestId, PathResult result, ResolvedGoal goal,
                                       long environmentVersion, RegionVersion regionVersion,
                                       TimedPath timedPath, long validUntilTick) {
        PlanStatus status = mapStatus(result.status());
        List<String> diagnostics = new ArrayList<>(result.diagnostics());
        if (timedPath != null && result.path() != null
                && (timedPath.path().environmentRevision() != result.path().environmentRevision()
                || !timedPath.path().waypoints().equals(result.path().waypoints()))) {
            status = PlanStatus.STALE;
            diagnostics.add("timedPath path does not match the planned path (revision or waypoints differ)");
        }
        if (regionVersion != null && !regionVersion.reliable()) {
            status = PlanStatus.STALE;
            diagnostics.add("regionVersion is not reliable (conservative STALE)");
        }
        List<PlanOutput.Precondition> preconditions = new ArrayList<>();
        if (goal != null) preconditions.add(new PlanOutput.Precondition("goal_resolved",
                "feet=" + goal.feetPosition() + " tolH=" + goal.horizontalTolerance(), true));
        boolean startOk = result.status() != PathStatus.START_BLOCKED;
        preconditions.add(new PlanOutput.Precondition("start_standable", "start is not blocked", startOk));
        if (timedPath != null) {
            preconditions.add(new PlanOutput.Precondition("timed_path",
                    "planStartTick=" + timedPath.planStartTick() + " arrivalTick=" + timedPath.arrivalTick()
                            + " dynamicRevision=" + timedPath.dynamicRevision(),
                    status == PlanStatus.SUCCESS || status == PlanStatus.PARTIAL));
        }
        if (regionVersion != null) {
            preconditions.add(new PlanOutput.Precondition("region_version",
                    "reliable=" + regionVersion.reliable() + " chunks=" + regionVersion.chunkCount()
                            + " envVersion=" + regionVersion.environmentVersion(),
                    regionVersion.reliable()));
        }
        Path path = timedPath != null && result.path() != null ? timedPath.path() : result.path();
        List<Action> actions = extractActions(path);
        ActionTrajectory trajectory = actions.isEmpty() ? null : actions.get(0).trajectory();
        PlanOutput.ExpectedMotionState expected = expectedState(path, goal);
        long until = validUntilTick;
        if (until < 0 && timedPath != null) {
            until = timedPath.planStartTick() + CAPABILITIES.limits().maxScheduleLeadTicks();
        }
        return new PlanOutput(planId, ProtocolVersion.VERSION, requestId, status, path,
                actions, timedPath, trajectory, goal, preconditions, expected, environmentVersion,
                regionVersion, until, result.statistics(), diagnostics);
    }

    private static List<Action> extractActions(Path path) {
        List<Action> actions = new ArrayList<>();
        if (path == null) return actions;
        for (io.geopath3d.path.PathSegment seg : path.segments()) {
            if (seg.hasAction()) actions.add(seg.action());
        }
        return actions;
    }

    private static PlanOutput.ExpectedMotionState expectedState(Path path, ResolvedGoal goal) {
        if (path == null) return null;
        io.geopath3d.math.Vector3 end = path.goal();
        float yaw = goal != null && !Float.isNaN(goal.yawDegrees()) ? goal.yawDegrees() : Float.NaN;
        return new PlanOutput.ExpectedMotionState(end, io.geopath3d.math.Vector3.ZERO, true, yaw);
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
