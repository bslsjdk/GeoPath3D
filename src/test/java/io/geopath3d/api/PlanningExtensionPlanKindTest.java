package io.geopath3d.api;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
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
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-41: extension-provided plan kinds (PlanningExtension.plan) executed through the public
 * facade, including fallback, rejection of unvalidated/stale paths, and goal+plan composition.
 */
class PlanningExtensionPlanKindTest {
    private static final String KIND = "PLUGIN_SAFE_WALK";

    private static EnvironmentSnapshot flat(boolean withWall) {
        java.util.List<CollisionObject> objs = new java.util.ArrayList<>();
        objs.add(new CollisionObject(1, new BoxShape(AABB.of(-4, -1, -4, 4, 0, 4)), Transform3D.IDENTITY));
        if (withWall) objs.add(new CollisionObject(2, new BoxShape(AABB.of(1, 0, -4, 2, 3, 4)), Transform3D.IDENTITY));
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, -4, -8, 8, 16, 8));
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, 0, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static MovementProfile profile() {
        return MinecraftPlayerProfiles.standing(MotionParameters.minecraftDefaults());
    }

    private static PlannerRequest request(GeoPath3D api, EnvironmentSnapshot env, Vector3 start, Vector3 goal) {
        MovementProfile profile = profile();
        return api.request().start(start).goal(goal).profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).build();
    }

    private static Path walkPath(EnvironmentSnapshot env, Vector3 from, Vector3 to) {
        MovementProfile profile = profile();
        CollisionWorld world = new CollisionWorld(env);
        ActionGenerator.Result r = new ActionGenerator(profile, world).generate(from, to, false);
        assertTrue(r.ok(), "walk action: " + r.reason());
        Action action = r.action();
        Path raw = Path.ofWithSegments(List.of(from, to), List.of(PathSegment.ofAction(action)),
                profile, env.revision());
        ValidationResult vr = new PathValidator(world).validate(raw);
        assertTrue(vr.valid(), "test path must validate: " + vr.failures());
        return raw.withValidation(vr);
    }

    private static final class PlanExtension implements PlanningExtension {
        final String kind;
        final PathResult result;
        final GoalSpec goalTypeSpec;
        int planCalls, resolveCalls;

        PlanExtension(String kind, PathResult result) {
            this.kind = kind; this.result = result; this.goalTypeSpec = null;
        }

        @Override public String id() { return "test.plan-ext"; }
        @Override public Set<GoalType> goalTypes() { return Set.of(GoalType.REGION); }
        @Override public Set<String> planKinds() { return Set.of(kind); }

        @Override public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
            resolveCalls++;
            return new GoalResolution(GoalResolution.Status.RESOLVED, spec.type(),
                    List.of(new ResolvedGoal(new Vector3(2.5, 0, 0.5), Float.NaN, Float.NaN, 0.1, 0.05)),
                    Set.of(MovementMode.WALK), List.of("extension goal"));
        }

        @Override public PathResult plan(String planKind, PlannerRequest request) {
            planCalls++;
            return result;
        }
    }

    @Test
    void extensionPlanKindProducesValidatedPlanOutput() {
        EnvironmentSnapshot env = flat(false);
        Vector3 from = new Vector3(0.5, 0, 0.5), to = new Vector3(2.5, 0, 0.5);
        GeoPath3D base = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        Path path = walkPath(env, from, to);
        PlanExtension ext = new PlanExtension(KIND,
                PathResult.success(path, new SearchStatistics(), env.revision(), List.of("from plugin")));
        GeoPath3D api = GeoPath3D.withExtensions(ext);
        PlannerRequest req = request(api, env, from, to);
        PlanOutput out = api.planOutput(KIND, req, 11L);
        assertEquals(PlanStatus.SUCCESS, out.status(), "diagnostics=" + out.diagnostics());
        assertNotNull(out.path());
        assertEquals(Path.ValidationStatus.VALID, out.path().validationStatus());
        assertEquals(1, ext.planCalls);
        assertTrue(api.capabilities().supportedPlanKinds().contains(KIND));
        assertTrue(out.diagnostics().contains("from plugin"));
        // the built-in engine must not claim or execute the extension kind
        PlanOutput unknown = base.planOutput(KIND, req, 12L);
        assertEquals(PlanStatus.UNSUPPORTED, unknown.status());
        assertNull(unknown.path());
    }

    @Test
    void unknownOrUnhandledPlanKindIsExplicitUnsupported() {
        EnvironmentSnapshot env = flat(false);
        Vector3 from = new Vector3(0.5, 0, 0.5), to = new Vector3(2.5, 0, 0.5);
        GeoPath3D plain = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PlanOutput unknown = plain.planOutput("NO_SUCH_KIND", request(plain, env, from, to), 1L);
        assertEquals(PlanStatus.UNSUPPORTED, unknown.status());
        assertTrue(unknown.diagnostics().get(0).contains("unsupported plan kind"));
        PlanExtension declining = new PlanExtension(KIND, null);
        GeoPath3D api = GeoPath3D.withExtensions(declining);
        PlanOutput out = api.planOutput(KIND, request(api, env, from, to), 2L);
        assertEquals(1, declining.planCalls);
        assertEquals(PlanStatus.UNSUPPORTED, out.status());
        assertTrue(out.diagnostics().get(0).contains("declared plan kind"));
    }

    @Test
    void facadeRejectsUnvalidatedOrCollidingExtensionPaths() {
        EnvironmentSnapshot open = flat(false);
        EnvironmentSnapshot walled = flat(true); // same revision, but a wall at x in [1,2]
        assertEquals(open.revision(), walled.revision());
        Vector3 from = new Vector3(0.5, 0, 0.5), to = new Vector3(2.5, 0, 0.5);
        // an action path that is valid in the open world but collides in the walled snapshot,
        // falsely marked VALID by the extension
        Path openPath = walkPath(open, from, to);
        PlanExtension badPath = new PlanExtension(KIND,
                PathResult.success(openPath, new SearchStatistics(), walled.revision(), List.of()));
        GeoPath3D api = GeoPath3D.withExtensions(badPath);
        PlanOutput out = api.planOutput(KIND, request(api, walled, from, to), 3L);
        assertEquals(PlanStatus.INTERNAL_ERROR, out.status());
        assertTrue(out.diagnostics().stream().anyMatch(d -> d.contains("independent revalidation")),
                "diagnostics=" + out.diagnostics());
        assertNull(out.path());

        // a success result without a VALID path is not accepted either
        Path raw = openPath.withValidationStatus(Path.ValidationStatus.UNVALIDATED, List.of());
        PlanExtension unvalidated = new PlanExtension(KIND,
                PathResult.success(raw, new SearchStatistics(), open.revision(), List.of()));
        GeoPath3D api2 = GeoPath3D.withExtensions(unvalidated);
        PlanOutput out2 = api2.planOutput(KIND, request(api2, open, from, to), 4L);
        assertEquals(PlanStatus.INTERNAL_ERROR, out2.status());
        assertTrue(out2.diagnostics().stream().anyMatch(d -> d.contains("without a validated path")),
                "diagnostics=" + out2.diagnostics());

        // a validated path for a different snapshot revision is stale and rejected
        Path wrongRevision = openPath.withEnvironmentRevision(open.revision() + 99)
                .withValidationStatus(Path.ValidationStatus.VALID, List.of());
        PlanExtension stale = new PlanExtension(KIND,
                PathResult.success(wrongRevision, new SearchStatistics(), open.revision() + 99, List.of()));
        GeoPath3D api3 = GeoPath3D.withExtensions(stale);
        PlanOutput out3 = api3.planOutput(KIND, request(api3, open, from, to), 5L);
        assertEquals(PlanStatus.INTERNAL_ERROR, out3.status());
        assertTrue(out3.diagnostics().stream().anyMatch(d -> d.contains("does not match request snapshot revision")),
                "diagnostics=" + out3.diagnostics());
    }

    @Test
    void goalResolutionAndExtensionPlanCompose() {
        EnvironmentSnapshot env = flat(false);
        Vector3 from = new Vector3(0.5, 0, 0.5), to = new Vector3(2.5, 0, 0.5);
        Path path = walkPath(env, from, to);
        PlanExtension ext = new PlanExtension(KIND,
                PathResult.success(path, new SearchStatistics(), env.revision(), List.of()));
        GeoPath3D api = GeoPath3D.withExtensions(ext);
        MovementProfile profile = profile();
        GoalContext ctx = GoalContext.of(env, player(), 0f, 0L, profile);
        GoalSpec spec = new GoalSpec.RegionGoal(AABB.of(1, 0, 0, 4, 1, 4));
        PlannerRequest req = request(api, env, from, new Vector3(0.5, 0, 0.5)); // goal replaced by resolution
        PlanOutput out = api.planOutput(KIND, req, spec, ctx, 21L);
        assertEquals(PlanStatus.SUCCESS, out.status(), "diagnostics=" + out.diagnostics());
        assertEquals(1, ext.resolveCalls);
        assertEquals(1, ext.planCalls);
        assertNotNull(out.resolvedGoal());
        assertEquals(new Vector3(2.5, 0, 0.5), out.resolvedGoal().feetPosition());
        assertEquals(path.goal(), out.path().goal());
        // snapshot revision mismatch between context and request is STALE, no extension call
        EnvironmentSnapshot other = new EnvironmentSnapshot(7, env.objects(), env.worldBounds());
        GoalContext staleCtx = GoalContext.of(other, player(), 0f, 0L, profile);
        PlanOutput stale = api.planOutput(KIND, req, spec, staleCtx, 22L);
        assertEquals(PlanStatus.STALE, stale.status());
        assertEquals(1, ext.resolveCalls);
    }

    @Test
    void nullSpecOrContextIsRejectedEvenWithExtensions() {
        EnvironmentSnapshot env = flat(false);
        PlanExtension ext = new PlanExtension(KIND,
                PathResult.success(walkPath(env, new Vector3(0.5, 0, 0.5), new Vector3(2.5, 0, 0.5)),
                        new SearchStatistics(), env.revision(), List.of()));
        GeoPath3D api = GeoPath3D.withExtensions(ext);
        GoalSpec spec = new GoalSpec.RegionGoal(AABB.of(1, 0, 0, 4, 1, 4));
        GoalContext ctx = GoalContext.of(env, player(), 0f, 0L, profile());
        assertThrows(IllegalArgumentException.class, () -> api.resolveGoal(null, ctx));
        assertThrows(IllegalArgumentException.class, () -> api.resolveGoal(spec, null));
        assertEquals(0, ext.resolveCalls, "extension must not be invoked with null arguments");
    }
}
