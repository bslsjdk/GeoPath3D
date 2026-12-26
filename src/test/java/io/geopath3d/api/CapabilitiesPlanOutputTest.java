package io.geopath3d.api;

import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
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
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CapabilitiesPlanOutputTest {
    private static EnvironmentSnapshot flat(long revision, double half) {
        CollisionObject floor = new CollisionObject(1, new BoxShape(AABB.of(-half, -1, -half, half, 0, half)),
                Transform3D.IDENTITY);
        return new EnvironmentSnapshot(revision, List.of(floor), AABB.of(-half - 4, -4, -half - 4, half + 4, 16, half + 4));
    }

    private static PlannerRequest request(GeoPath3D api, EnvironmentSnapshot env, Vector3 start, Vector3 goal) {
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        return api.request().start(start).goal(goal).profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).build();
    }

    private static PlayerState player(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    @Test
    void capabilitiesReportMatchesImplementedContract() {
        GeoPath3D api = new GeoPath3D();
        Capabilities caps = api.capabilities();
        assertEquals("1.0", caps.protocolVersion());
        for (GoalType t : GoalType.values()) assertTrue(caps.supportsGoalType(t), "goal type " + t);
        assertTrue(caps.supportsMovementMode(MovementMode.WALK));
        assertTrue(caps.supportsMovementMode(MovementMode.STEP_UP));
        assertTrue(caps.supportsMovementMode(MovementMode.JUMP));
        assertTrue(caps.supportsMovementMode(MovementMode.WAIT));
        assertTrue(caps.supportsMovementMode(MovementMode.STOP));
        assertTrue(caps.supportsMovementMode(MovementMode.LOOK_AT));
        assertFalse(caps.supportsMovementMode(MovementMode.SPRINT));
        assertFalse(caps.supportsMovementMode(MovementMode.SNEAK));
        assertFalse(caps.supportsMovementMode(MovementMode.SWIM));
        assertFalse(caps.supportsMovementMode(MovementMode.CLIMB));
        assertFalse(caps.supportsMovementMode(null));
        assertFalse(caps.supportsGoalType(null));
        assertEquals(600, caps.limits().maxScheduleLeadTicks());
        assertEquals(0.003, caps.limits().atRestVelocityThreshold());
        assertEquals(16, caps.limits().maxProgramDepth());
        assertEquals(1024, caps.limits().maxSnapshotBlocksPerSlice());
        assertTrue(caps.limits().defaultInteractionReach() > 0);
        assertThrows(UnsupportedOperationException.class, () -> caps.supportedGoalTypes().clear());
        assertNotNull(caps.motionModel());
        assertNotNull(caps.dynamicEntityModel());
        assertFalse(caps.worldStateRequirements().isEmpty());
    }

    @Test
    void planOutputWrapsPathResultAndIsExecutableOnlyWhenValid() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(7, 8);
        PlanOutput out = api.planOutput(request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0)));
        assertEquals(PlanStatus.SUCCESS, out.status());
        assertTrue(out.executable());
        assertEquals("1.0", out.protocolVersion());
        assertTrue(out.planId() > 0);
        assertNotNull(out.path());
        assertEquals(7, out.environmentVersion());
        assertNull(out.resolvedGoal());
        assertNotNull(out.expectedMotionState());
        assertEquals(new Vector3(2, 0, 0), out.expectedMotionState().position());
        assertFalse(out.preconditions().isEmpty());
        assertTrue(out.preconditions().stream().anyMatch(p -> p.kind().equals("start_standable") && p.satisfied()));
        assertTrue(out.statistics() != null);

        PlanOutput out2 = api.planOutput(request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0)));
        assertTrue(out2.planId() > out.planId(), "plan ids are monotonic");
    }

    @Test
    void planOutputWithGoalSpecResolvesGoalAndRefusesBlockedGoal() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(3, 8);
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        GoalContext ctx = new GoalContext(env, player(0, 0, 0), 0f, 12L, Map.of(), profile, 4.5, 1.62);
        PlannerRequest req = request(api, env, new Vector3(0, 0, 0), new Vector3(5, 0, 5));

        PlanOutput ok = api.planOutput(req, new GoalSpec.WorldPosition(new Vector3(2, 0, 0)), ctx, 42L);
        assertEquals(PlanStatus.SUCCESS, ok.status());
        assertTrue(ok.executable());
        assertEquals(42L, ok.requestId());
        assertNotNull(ok.resolvedGoal());
        assertEquals(new Vector3(2, 0, 0), ok.resolvedGoal().feetPosition());
        assertTrue(ok.preconditions().stream().anyMatch(p -> p.kind().equals("goal_resolved") && p.satisfied()));
        assertEquals(new Vector3(2, 0, 0), ok.path().goal());

        PlanOutput blocked = api.planOutput(req, new GoalSpec.WorldPosition(new Vector3(0, 5, 0)), ctx, 43L);
        assertEquals(PlanStatus.UNREACHABLE, blocked.status());
        assertFalse(blocked.executable());
        assertNull(blocked.resolvedGoal());
        assertTrue(blocked.diagnostics().stream().anyMatch(d -> d.contains("goal resolution status=UNREACHABLE")));
    }

    @Test
    void resolveGoalExposesResolutionThroughFacade() {
        GeoPath3D api = new GeoPath3D();
        EnvironmentSnapshot env = flat(1, 8);
        GoalContext ctx = new GoalContext(env, player(0, 0, 0), 0f, 1L, Map.of(),
                MinecraftPlayerProfiles.standing(), 4.5, 1.62);
        GoalResolution res = api.resolveGoal(new GoalSpec.WorldPosition(new Vector3(1, 0, 1)), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, res.status());
        assertEquals(new Vector3(1, 0, 1), res.best().feetPosition());
    }

    @Test
    void planStatusMappingAndNullGuards() {
        GeoPath3D api = new GeoPath3D();
        assertThrows(IllegalArgumentException.class, () -> api.planOutput(null));
        assertThrows(IllegalArgumentException.class, () -> api.planOutput(
                request(api, flat(1, 4), new Vector3(0, 0, 0), new Vector3(1, 0, 0)), null, null, 1L));
        PlanOutput.Precondition p = new PlanOutput.Precondition("k", null, true);
        assertEquals("", p.detail());
        assertThrows(IllegalArgumentException.class, () -> new PlanOutput.Precondition(" ", "x", true));
        assertThrows(IllegalArgumentException.class, () -> new PlanOutput.Precondition(null, "x", true));
    }
}
