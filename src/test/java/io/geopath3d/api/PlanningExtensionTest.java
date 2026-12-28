package io.geopath3d.api;

import io.geopath3d.api.extension.PlanningExtension;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.api.goal.ResolvedGoal;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-39 (stage 7): third-party planning extensions can plug into the GeoPath3D facade
 * without changing engine code: goal resolution, capability declarations, validation and the
 * built-in fallback path.
 */
class PlanningExtensionTest {
    private static EnvironmentSnapshot flat() {
        CollisionObject floor = new CollisionObject(1,
                new BoxShape(AABB.of(-4, -1, -4, 4, 0, 4)), Transform3D.IDENTITY);
        return new EnvironmentSnapshot(1, List.of(floor), AABB.of(-8, -4, -8, 8, 16, 8));
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, 0, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static final class PickFeetExtension implements PlanningExtension {
        final Vector3 feet;
        final Set<GoalType> goalTypes;
        final Set<MovementMode> modes;
        final Set<String> planKinds;
        int calls;

        PickFeetExtension(Vector3 feet, Set<GoalType> goalTypes, Set<MovementMode> modes, Set<String> planKinds) {
            this.feet = feet; this.goalTypes = goalTypes; this.modes = modes; this.planKinds = planKinds;
        }

        @Override public String id() { return "test.pick-feet"; }
        @Override public Set<GoalType> goalTypes() { return goalTypes; }
        @Override public Set<MovementMode> movementModes() { return modes; }
        @Override public Set<String> planKinds() { return planKinds; }

        @Override public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
            calls++;
            if (feet == null) return null;
            return new GoalResolution(GoalResolution.Status.RESOLVED, spec.type(),
                    List.of(new ResolvedGoal(feet, Float.NaN, Float.NaN, 0.1, 0.05)),
                    Set.of(MovementMode.WALK), List.of("picked by extension"));
        }
    }

    private static PickFeetExtension picker(Vector3 feet) {
        return new PickFeetExtension(feet, Set.of(GoalType.REGION), Set.of(), Set.of("PLUGIN_REGION_PICK"));
    }

    @Test
    void extensionResolvesDeclaredGoalTypeBeforeBuiltin() {
        EnvironmentSnapshot env = flat();
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        GoalContext ctx = GoalContext.of(env, player(), 0f, 0L, profile);
        GoalSpec spec = new GoalSpec.RegionGoal(AABB.of(1, 0, 0, 4, 1, 4));

        GeoPath3D plain = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GoalResolution plainRes = plain.resolveGoal(spec, ctx);
        assertTrue(plainRes.resolved(), "builtin region resolution must work without extensions");

        PickFeetExtension ext = picker(new Vector3(2.5, 0, 0.5));
        GeoPath3D api = GeoPath3D.withExtensions(ext);
        GoalResolution extRes = api.resolveGoal(spec, ctx);
        assertTrue(extRes.resolved());
        assertEquals(new Vector3(2.5, 0, 0.5), extRes.best().feetPosition());
        assertEquals(List.of("picked by extension"), extRes.diagnostics());
        assertEquals(1, ext.calls);
        assertEquals(1, api.extensions().size());
        assertEquals("test.pick-feet", api.extensions().get(0).id());

        // planOutput(request, spec, ctx, ...) goes through the same extension resolution
        PlannerRequest req = api.request().start(new Vector3(0.5, 0, 0.5)).goal(new Vector3(2.5, 0, 0.5))
                .profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).build();
        PlanOutput out = api.planOutput(req, spec, ctx, 7L);
        assertEquals(PlanStatus.SUCCESS, out.status(), "diagnostics=" + out.diagnostics());
        assertNotNull(out.resolvedGoal());
        assertEquals(new Vector3(2.5, 0, 0.5), out.resolvedGoal().feetPosition());
    }

    @Test
    void extensionReturningNullFallsBackToBuiltin() {
        EnvironmentSnapshot env = flat();
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        GoalContext ctx = GoalContext.of(env, player(), 0f, 0L, profile);
        GoalSpec spec = new GoalSpec.RegionGoal(AABB.of(1, 0, 0, 4, 1, 4));
        PickFeetExtension declining = picker(null);
        GeoPath3D api = GeoPath3D.withExtensions(declining);
        GoalResolution got = api.resolveGoal(spec, ctx);
        GoalResolution expected = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING).resolveGoal(spec, ctx);
        assertEquals(1, declining.calls);
        assertEquals(expected, got, "declining extension must fall back to the built-in resolver");
    }

    @Test
    void extensionCapabilitiesAreMergedIntoReport() {
        GeoPath3D plain = new GeoPath3D();
        assertTrue(plain.capabilities().supportsMovementMode(MovementMode.SNEAK), "0.5.0 base supports SNEAK");
        assertFalse(plain.capabilities().supportsMovementMode(MovementMode.CLIMB), "CLIMB stays unsupported");
        assertFalse(plain.capabilities().supportedPlanKinds().contains("PLUGIN_REGION_PICK"));
        assertTrue(plain.extensions().isEmpty());

        PickFeetExtension ext = new PickFeetExtension(new Vector3(2.5, 0, 0.5),
                Set.of(GoalType.REGION), Set.of(MovementMode.CLIMB), Set.of("PLUGIN_REGION_PICK"));
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(ext));
        Capabilities caps = api.capabilities();
        assertEquals("1.0", caps.protocolVersion());
        assertTrue(caps.supportsMovementMode(MovementMode.CLIMB), "extension-declared movement mode");
        assertTrue(caps.supportedPlanKinds().contains("PLUGIN_REGION_PICK"), "extension plan kind");
        assertTrue(caps.supportedPlanKinds().contains("PATH"), "builtin plan kinds preserved");
        assertTrue(caps.motionModel().contains("extension test.pick-feet:1"), caps.motionModel());
        assertEquals(plain.capabilities().limits(), caps.limits());
        assertFalse(plain.capabilities().supportsMovementMode(MovementMode.CLIMB),
                "a plain engine must not be affected by another instance's extensions");
    }

    @Test
    void invalidExtensionsAreRejected() {
        java.util.List<PlanningExtension> withNull = new java.util.ArrayList<>();
        withNull.add(null);
        assertThrows(IllegalArgumentException.class,
                () -> new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, withNull));
        PlanningExtension blankId = new PlanningExtension() {
            @Override public String id() { return "  "; }
        };
        assertThrows(IllegalArgumentException.class,
                () -> new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(blankId)));
        PickFeetExtension a = picker(new Vector3(2.5, 0, 0.5));
        PickFeetExtension b = picker(new Vector3(3.5, 0, 0.5));
        assertThrows(IllegalArgumentException.class,
                () -> new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(a, b)), "duplicate id");
        PlanningExtension nullGoals = new PickFeetExtension(new Vector3(2.5, 0, 0.5), null, Set.of(), Set.of());
        assertThrows(IllegalArgumentException.class,
                () -> new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(nullGoals)));
        PlanningExtension nullPlanKind = new PickFeetExtension(new Vector3(2.5, 0, 0.5),
                Set.of(GoalType.REGION), Set.of(), java.util.Collections.<String>singleton(null));
        assertThrows(IllegalArgumentException.class,
                () -> new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(nullPlanKind)));
    }

    @Test
    void wrongResolutionTypeFromExtensionIsRejected() {
        EnvironmentSnapshot env = flat();
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        GoalContext ctx = GoalContext.of(env, player(), 0f, 0L, profile);
        PlanningExtension wrong = new PlanningExtension() {
            @Override public String id() { return "test.wrong-type"; }
            @Override public Set<GoalType> goalTypes() { return Set.of(GoalType.REGION); }
            @Override public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
                return new GoalResolution(GoalResolution.Status.RESOLVED, GoalType.BLOCK_CENTER,
                        List.of(new ResolvedGoal(new Vector3(2.5, 0, 0.5), Float.NaN, Float.NaN, 0.1, 0.05)),
                        Set.of(MovementMode.WALK), List.of());
            }
        };
        GeoPath3D api = GeoPath3D.withExtensions(wrong);
        assertThrows(IllegalArgumentException.class,
                () -> api.resolveGoal(new GoalSpec.RegionGoal(AABB.of(1, 0, 0, 4, 1, 4)), ctx));
    }
}
