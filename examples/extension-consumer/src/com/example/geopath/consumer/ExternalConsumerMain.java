package com.example.geopath.consumer;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.Capabilities;
import io.geopath3d.api.CapabilityEntry;
import io.geopath3d.api.CapabilityMatrix;
import io.geopath3d.api.CapabilityStatus;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.MovementMode;
import io.geopath3d.api.PlanOutput;
import io.geopath3d.api.PlanStatus;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.api.extension.PlanningExtension;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.api.goal.ResolvedGoal;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.PathStatus;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchStatistics;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;

import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * External consumer of GeoPath3D: compiled and run with ONLY the published GeoPath3D jar on
 * the classpath (no test classes, no source tree). It demonstrates a third-party
 * {@link PlanningExtension} that:
 *  - resolves GoalType.REGION with its own selection semantics;
 *  - provides a custom plan kind {@code EXAMPLE_SNEAK_ROUTE} implemented through
 *    {@link PlanningExtension#plan(String, PlannerRequest)};
 *  - declares MovementMode.SNEAK, ActionKind.WALK and its plan kind in capabilities;
 * and it exercises registration/conflict/error/lifecycle behaviour of the public API.
 */
public final class ExternalConsumerMain {
    private static final String PLAN_KIND = "EXAMPLE_SNEAK_ROUTE";
    private static final Vector3 START = new Vector3(0.5, 0, 0.5);
    private static final Vector3 PICKED = new Vector3(2.5, 0, 0.5);
    private static final AABB REGION = AABB.of(1, 0, 0, 4, 1, 4);
    private static int checks;

    private static void check(String name, boolean ok, String detail) {
        checks++;
        if (!ok) throw new AssertionError("FAILED check '" + name + "': " + detail);
        System.out.println("OK  " + name);
    }

    private static void check(String name, boolean ok) { check(name, ok, ""); }

    private static EnvironmentSnapshot world() {
        CollisionObject floor = new CollisionObject(1,
                new BoxShape(AABB.of(-4, -1, -4, 4, 0, 4)), Transform3D.IDENTITY);
        return new EnvironmentSnapshot(1, List.of(floor), AABB.of(-8, -4, -8, 8, 16, 8));
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, 0, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static PlannerRequest request(GeoPath3D api, EnvironmentSnapshot env, MovementProfile profile,
                                          Vector3 start, Vector3 goal) {
        return request(api, env, profile, start, goal, null);
    }

    private static PlannerRequest request(GeoPath3D api, EnvironmentSnapshot env, MovementProfile profile,
                                          Vector3 start, Vector3 goal, MovementMode mode) {
        var builder = api.request().start(start).goal(goal).profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR);
        if (mode != null) builder.mode(mode);
        return builder.build();
    }

    /** Third-party extension: region selection + a custom plan kind implemented via SNEAK. */
    static final class SneakRouteExtension implements PlanningExtension {
        final AtomicInteger resolveCalls = new AtomicInteger();
        final AtomicInteger planCalls = new AtomicInteger();
        final boolean decline;
        final String id;

        SneakRouteExtension(boolean decline) { this(decline, "com.example.sneak-route"); }
        SneakRouteExtension(boolean decline, String id) { this.decline = decline; this.id = id; }

        @Override public String id() { return id; }
        @Override public String version() { return "1.0.0"; }
        @Override public Set<GoalType> goalTypes() { return Set.of(GoalType.REGION); }
        @Override public Set<MovementMode> movementModes() { return Set.of(MovementMode.SNEAK); }
        @Override public Set<ActionKind> actionKinds() { return Set.of(ActionKind.WALK); }
        @Override public Set<String> planKinds() { return Set.of(PLAN_KIND); }

        @Override public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
            resolveCalls.incrementAndGet();
            if (decline) return null;
            return new GoalResolution(GoalResolution.Status.RESOLVED, spec.type(),
                    List.of(new ResolvedGoal(PICKED, Float.NaN, Float.NaN, 0.1, 0.05)),
                    Set.of(MovementMode.WALK), List.of("example: region point picked by extension"));
        }

        @Override public PathResult plan(String planKind, PlannerRequest request) {
            planCalls.incrementAndGet();
            if (decline || !PLAN_KIND.equals(planKind)) return null;
            if (!request.start().equals(START) || !request.goal().equals(PICKED))
                return PathResult.failure(PathStatus.NO_PATH, null, new SearchStatistics(),
                        request.snapshot().revision(), List.of("example: unsupported start/goal"));
            // The extension uses only public API: build a crouched profile, generate a real
            // SNEAK action, validate the path with the public PathValidator and return it.
            MovementProfile sneakProfile = MinecraftPlayerProfiles.fromStateForMode(player(),
                    MotionParameters.minecraftDefaults(), null, false, MovementMode.SNEAK);
            CollisionWorld world = new CollisionWorld(request.snapshot());
            ActionGenerator.Result gen = new ActionGenerator(sneakProfile, world)
                    .generate(START, PICKED, false, MovementMode.SNEAK);
            if (!gen.ok())
                return PathResult.failure(PathStatus.NO_PATH, null, new SearchStatistics(),
                        request.snapshot().revision(), List.of("example: " + gen.reason()));
            Action action = gen.action();
            Path raw = Path.ofWithSegments(List.of(action.start(), action.end()),
                    List.of(PathSegment.ofAction(action)), sneakProfile, request.snapshot().revision());
            ValidationResult validation = new PathValidator(world).validate(raw);
            if (!validation.valid())
                return PathResult.failure(PathStatus.INTERNAL_ERROR, null, new SearchStatistics(),
                        request.snapshot().revision(), validation.failures());
            return PathResult.success(raw.withValidation(validation), new SearchStatistics(),
                    request.snapshot().revision(), List.of("example: SNEAK route"));
        }
    }

    /** Builds and validates a WALK action path using only public API (helper for the lying test). */
    private static Path validatedWalk(EnvironmentSnapshot env, MovementProfile profile, Vector3 from, Vector3 to) {
        CollisionWorld world = new CollisionWorld(env);
        ActionGenerator.Result gen = new ActionGenerator(profile, world).generate(from, to, false);
        if (!gen.ok()) throw new AssertionError("generator failed: " + gen.reason());
        Action action = gen.action();
        Path raw = Path.ofWithSegments(List.of(action.start(), action.end()),
                List.of(PathSegment.ofAction(action)), profile, env.revision());
        ValidationResult vr = new PathValidator(world).validate(raw);
        if (!vr.valid()) throw new AssertionError("validation failed: " + vr.failures());
        return raw.withValidation(vr);
    }

    public static void main(String[] args) {
        String implVersion = GeoPath3D.class.getPackage().getImplementationVersion();
        check("jar manifest carries implementation version", implVersion != null && !implVersion.isBlank(),
                "Implementation-Version=" + implVersion);

        EnvironmentSnapshot env = world();
        MovementProfile profile = MinecraftPlayerProfiles.standing(MotionParameters.minecraftDefaults());
        PlayerState player = player();
        GoalContext ctx = GoalContext.of(env, player, 0f, 0L, profile);
        GoalSpec spec = new GoalSpec.RegionGoal(REGION);

        SneakRouteExtension ext = new SneakRouteExtension(false);
        GeoPath3D api = GeoPath3D.withExtensions(ext);

        // --- registration + capabilities ---
        check("extension is registered", api.extensions().size() == 1 && api.extensions().get(0) == ext);
        Capabilities caps = api.capabilities();
        check("extension plan kind is advertised", caps.supportedPlanKinds().contains(PLAN_KIND));
        check("extension movement mode is advertised", caps.supportsMovementMode(MovementMode.SNEAK));
        check("motionModel records extension id:version",
                caps.motionModel().contains("extension com.example.sneak-route:1.0.0"), caps.motionModel());
        check("base protocol version is preserved", "1.0".equals(caps.protocolVersion()));
        Capabilities baseCaps = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING).capabilities();
        check("plain engine does not advertise the extension plan kind",
                !baseCaps.supportedPlanKinds().contains(PLAN_KIND));
        check("plain engine advertises SNEAK since 0.5.0", baseCaps.supportsMovementMode(MovementMode.SNEAK));
        check("plain engine keeps SWIM/CLIMB unsupported",
                !baseCaps.supportsMovementMode(MovementMode.SWIM)
                        && !baseCaps.supportsMovementMode(MovementMode.CLIMB));

        // --- v0.6.0 explicit capability matrix through public jar only ---
        GeoPath3D baseEngine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        CapabilityMatrix matrix = baseEngine.capabilityMatrix();
        CapabilityMatrix builtin = CapabilityMatrix.engine();
        check("capability matrix is the built-in engine matrix", matrix.equals(builtin)
                && matrix.entries().size() == 17 && matrix.supported().size() == 10
                && matrix.unverified().isEmpty() && matrix.unsupported().size() == 7,
                "entries=" + matrix.entries().size() + " supported=" + matrix.supported().size()
                        + " unverified=" + matrix.unverified().size()
                        + " unsupported=" + matrix.unsupported().size());
        check("SWIM/CLIMB and vehicles are explicitly UNSUPPORTED with reasons",
                matrix.status("movement.swim").orElseThrow() == CapabilityStatus.UNSUPPORTED
                        && matrix.status("movement.climb").orElseThrow() == CapabilityStatus.UNSUPPORTED
                        && matrix.status(CapabilityMatrix.VEHICLE_BOAT).orElseThrow() == CapabilityStatus.UNSUPPORTED
                        && matrix.status(CapabilityMatrix.VEHICLE_MINECART).orElseThrow() == CapabilityStatus.UNSUPPORTED
                        && matrix.status(CapabilityMatrix.VEHICLE_HORSE).orElseThrow() == CapabilityStatus.UNSUPPORTED
                        && !matrix.entry("movement.swim").orElseThrow().reason().isBlank()
                        && !matrix.entry(CapabilityMatrix.VEHICLE_BOAT).orElseThrow().reason().isBlank());
        check("request modes are only WALK/SPRINT/SNEAK",
                baseCaps.supportsRequestMode(MovementMode.WALK)
                        && baseCaps.supportsRequestMode(MovementMode.SPRINT)
                        && baseCaps.supportsRequestMode(MovementMode.SNEAK)
                        && !baseCaps.supportsRequestMode(MovementMode.SWIM)
                        && !baseCaps.supportsRequestMode(MovementMode.CLIMB)
                        && !baseCaps.supportsRequestMode(MovementMode.STEP_UP)
                        && matrix.requestModeSupported(MovementMode.STEP_UP) == false
                        && matrix.requestModeSupported(MovementMode.SPRINT) == true);
        check("action/execution primitives are supported but not request modes",
                baseCaps.supportsMovementMode(MovementMode.JUMP)
                        && baseCaps.supportsMovementMode(MovementMode.FALL)
                        && baseCaps.supportsMovementMode(MovementMode.WAIT)
                        && baseCaps.supportsMovementMode(MovementMode.STOP)
                        && baseCaps.supportsMovementMode(MovementMode.LOOK_AT)
                        && !baseCaps.supportsRequestMode(MovementMode.JUMP)
                        && !baseCaps.supportsRequestMode(MovementMode.WAIT));
        check("unknown capability id is absent (never supported)",
                matrix.entry("movement.unknown").isEmpty() && matrix.status("movement.unknown").isEmpty());
        CapabilityEntry pending = new CapabilityEntry("movement.example", CapabilityStatus.UNVERIFIED,
                "requires real-client probe");
        CapabilityMatrix custom = new CapabilityMatrix(List.of(pending,
                new CapabilityEntry("movement.walk", CapabilityStatus.SUPPORTED, "")));
        check("custom matrix keeps UNVERIFIED distinct from supported/unsupported",
                custom.unverified().size() == 1 && custom.unsupported().isEmpty()
                        && custom.status("movement.example").orElseThrow() == CapabilityStatus.UNVERIFIED);

        // --- goal resolution through the extension ---
        GoalResolution resolution = api.resolveGoal(spec, ctx);
        check("extension resolves declared goal type", resolution.resolved()
                && resolution.best().feetPosition().equals(PICKED) && ext.resolveCalls.get() == 1,
                String.valueOf(resolution));

        // --- custom plan kind through the extension ---
        PlannerRequest req = request(api, env, profile, START, PICKED);
        PlanOutput out = api.planOutput(PLAN_KIND, req, spec, ctx, 42L);
        check("extension plan output succeeds", out.status() == PlanStatus.SUCCESS,
                "status=" + out.status() + " diagnostics=" + out.diagnostics());
        check("resolved goal is attached", out.resolvedGoal() != null
                && out.resolvedGoal().feetPosition().equals(PICKED));
        check("path is validated and ends within the resolved tolerance", out.path() != null
                && out.path().validationStatus() == Path.ValidationStatus.VALID
                && Math.abs(out.path().goal().x() - PICKED.x()) <= 0.1
                && Math.abs(out.path().goal().y() - PICKED.y()) <= 1e-9
                && Math.abs(out.path().goal().z() - PICKED.z()) <= 1e-9,
                String.valueOf(out.path() == null ? null : out.path().goal()));
        check("action carries the SNEAK mode", out.actions().size() == 1
                && "SNEAK".equals(out.actions().get(0).params().get("mode")),
                String.valueOf(out.actions().isEmpty() ? null : out.actions().get(0).params()));
        check("extension plan hook was called once", ext.planCalls.get() == 1);

        // --- conflict / order semantics: first non-null handler wins ---
        SneakRouteExtension declining = new SneakRouteExtension(true, "com.example.sneak-route-declining");
        GeoPath3D apiFallback = GeoPath3D.withExtensions(declining,
                new SneakRouteExtension(false, "com.example.sneak-route-second"));
        GoalResolution fallbackRes = apiFallback.resolveGoal(spec, ctx);
        check("declining extension falls through to the next one",
                fallbackRes.resolved() && declining.resolveCalls.get() == 1);
        PlanOutput fallbackOut = apiFallback.planOutput(PLAN_KIND, req, 7L);
        check("declining plan hook falls through to the next extension",
                fallbackOut.status() == PlanStatus.SUCCESS && declining.planCalls.get() == 1,
                String.valueOf(fallbackOut.status()));

        // --- explicit unsupported / error handling ---
        PlanOutput unknownKind = api.planOutput("NO_SUCH_PLAN_KIND", req, 8L);
        check("unknown plan kind is explicitly UNSUPPORTED", unknownKind.status() == PlanStatus.UNSUPPORTED);
        try {
            api.resolveGoal(null, ctx);
            check("null spec rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("null spec rejected", true);
        }
        try {
            api.resolveGoal(spec, null);
            check("null context rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("null context rejected", true);
        }
        try {
            GeoPath3D.withExtensions(ext, new SneakRouteExtension(false));
            check("duplicate extension id rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("duplicate extension id rejected", true);
        }
        PlanningExtension bad = new PlanningExtension() {
            @Override public String id() { return "com.example.invalid"; }
            @Override public Set<GoalType> goalTypes() { return null; }
        };
        try {
            GeoPath3D.withExtensions(bad);
            check("null capability declaration rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("null capability declaration rejected", true);
        }
        PlanningExtension wrongType = new PlanningExtension() {
            @Override public String id() { return "com.example.wrong-type"; }
            @Override public Set<GoalType> goalTypes() { return Set.of(GoalType.REGION); }
            @Override public GoalResolution resolveGoal(GoalSpec s, GoalContext c) {
                return new GoalResolution(GoalResolution.Status.RESOLVED, GoalType.BLOCK_CENTER,
                        List.of(new ResolvedGoal(PICKED, Float.NaN, Float.NaN, 0.1, 0.05)),
                        Set.of(MovementMode.WALK), List.of());
            }
        };
        try {
            GeoPath3D.withExtensions(wrongType).resolveGoal(spec, ctx);
            check("wrong resolution goal type rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("wrong resolution goal type rejected", true);
        }
        // an extension cannot smuggle a colliding path through by marking it VALID: the request
        // snapshot has a wall (same revision number as the open world the path was built for).
        EnvironmentSnapshot walled = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(1, new BoxShape(AABB.of(-4, -1, -4, 4, 0, 4)), Transform3D.IDENTITY),
                        new CollisionObject(2, new BoxShape(AABB.of(1, 0, -4, 2, 3, 4)), Transform3D.IDENTITY)),
                AABB.of(-8, -4, -8, 8, 16, 8));
        PlannerRequest walledReq = request(api, walled, profile, START, PICKED);
        Path openPath = validatedWalk(env, profile, START, PICKED);
        PlanningExtension lying = new PlanningExtension() {
            @Override public String id() { return "com.example.lying-plan"; }
            @Override public Set<String> planKinds() { return Set.of("LYING_KIND"); }
            @Override public PathResult plan(String planKind, PlannerRequest request) {
                return PathResult.success(openPath, new SearchStatistics(),
                        request.snapshot().revision(), List.of());
            }
        };
        PlanOutput lyingOut = GeoPath3D.withExtensions(lying).planOutput("LYING_KIND", walledReq, 9L);
        check("facade independently revalidates extension paths",
                lyingOut.status() == PlanStatus.INTERNAL_ERROR && lyingOut.path() == null,
                "status=" + lyingOut.status() + " diagnostics=" + lyingOut.diagnostics());

        // --- built-in MovementMode usage through the public facade request builder (0.4.3) ---
        PathResult walkPlan = api.plan(request(api, env, profile, START, PICKED));
        check("default WALK plan succeeds without action mode params", walkPlan.status() == PathStatus.SUCCESS
                && walkPlan.path().segments().stream().filter(seg -> seg.action() != null)
                .allMatch(seg -> !seg.action().params().containsKey("mode")),
                String.valueOf(walkPlan.status()));
        MovementProfile sneakProfile = MinecraftPlayerProfiles.fromStateForMode(player,
                MotionParameters.minecraftDefaults(), null, false, MovementMode.SNEAK);
        PlannerRequest sprintReq = request(api, env, profile, START, PICKED, MovementMode.SPRINT);
        PlannerRequest sneakReq = request(api, env, sneakProfile, START, PICKED, MovementMode.SNEAK);
        check("request carries the selected mode", sprintReq.mode() == MovementMode.SPRINT
                && sneakReq.mode() == MovementMode.SNEAK && walkPlan.path() != null);
        PlanOutput sprintOut = api.planOutput(sprintReq);
        PlanOutput sneakOut = api.planOutput(sneakReq);
        check("facade plans SPRINT mode", sprintOut.status() == PlanStatus.SUCCESS
                && !sprintOut.actions().isEmpty()
                && sprintOut.actions().stream().allMatch(a -> "SPRINT".equals(a.params().get("mode"))),
                "status=" + sprintOut.status() + " diagnostics=" + sprintOut.diagnostics());
        check("facade plans SNEAK mode with crouched profile", sneakOut.status() == PlanStatus.SUCCESS
                && !sneakOut.actions().isEmpty()
                && sneakOut.actions().stream().allMatch(a -> "SNEAK".equals(a.params().get("mode"))),
                "status=" + sneakOut.status() + " diagnostics=" + sneakOut.diagnostics());
        try {
            request(api, env, profile, START, PICKED, MovementMode.SWIM);
            check("unsupported request mode rejected", false, "no exception");
        } catch (IllegalArgumentException expected) {
            check("unsupported request mode rejected", true);
        }

        // --- lifecycle: engines are immutable; removing an extension restores built-in behaviour ---
        GeoPath3D plain = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GoalResolution builtinRes = plain.resolveGoal(spec, ctx);
        check("built-in resolution still works without extensions", builtinRes.resolved());
        check("plain engine rejects the extension plan kind",
                plain.planOutput(PLAN_KIND, req, 10L).status() == PlanStatus.UNSUPPORTED);
        check("extension is reusable with another engine", GeoPath3D.withExtensions(ext)
                .resolveGoal(spec, ctx).resolved());

        System.out.println("EXTERNAL CONSUMER OK: " + checks + " checks passed (protocol="
                + caps.protocolVersion() + ")");
    }
}
