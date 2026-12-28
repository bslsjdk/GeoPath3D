package io.geopath3d.api;

import io.geopath3d.action.Action;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.PathStatus;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** PHASE-41: movement mode selection through the public PlannerRequest builder / facade. */
class PlannerRequestModeTest {
    private static EnvironmentSnapshot flat(boolean ceiling) {
        List<CollisionObject> objs = new ArrayList<>();
        objs.add(new CollisionObject(1, new BoxShape(AABB.of(-2, -1, -2, 8, 0, 2)), Transform3D.IDENTITY));
        if (ceiling) objs.add(new CollisionObject(2, new BoxShape(AABB.of(-2, 1.5, -2, 8, 2, 2)), Transform3D.IDENTITY));
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, -4, -8, 8, 16, 8));
    }

    private static PlayerState state() {
        return PlayerState.ofMinecraftFeet(0.5, 0, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static MovementProfile walkProfile() {
        return MinecraftPlayerProfiles.standing(MotionParameters.minecraftDefaults());
    }

    private static MovementProfile sneakProfile() {
        return MinecraftPlayerProfiles.fromStateForMode(state(), MotionParameters.minecraftDefaults(),
                null, false, MovementMode.SNEAK);
    }

    private static PlannerRequest req(GeoPath3D api, EnvironmentSnapshot env, MovementProfile profile,
                                      MovementMode mode) {
        PlannerRequestBuilder b = api.request().start(new Vector3(0.5, 0, 0.5)).goal(new Vector3(4.5, 0, 0.5))
                .profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR);
        if (mode != null) b.mode(mode);
        return b.build();
    }

    private static int totalTicks(PathResult r) {
        int ticks = 0;
        for (PathSegment s : r.path().segments()) if (s.action() != null) ticks += s.action().ticks();
        return ticks;
    }

    @Test
    void facadePlansSprintAndSneakModes() {
        EnvironmentSnapshot env = flat(false);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PathResult walk = api.plan(req(api, env, walkProfile(), null));
        PathResult sprint = api.plan(req(api, env, walkProfile(), MovementMode.SPRINT));
        PathResult sneak = api.plan(req(api, env, sneakProfile(), MovementMode.SNEAK));
        assertEquals(PathStatus.SUCCESS, walk.status(), "walk: " + walk.diagnostics());
        assertEquals(PathStatus.SUCCESS, sprint.status(), "sprint: " + sprint.diagnostics());
        assertEquals(PathStatus.SUCCESS, sneak.status(), "sneak: " + sneak.diagnostics());
        assertTrue(totalTicks(sprint) < totalTicks(walk),
                "sprint ticks " + totalTicks(sprint) + " < walk ticks " + totalTicks(walk));
        assertTrue(totalTicks(sneak) > totalTicks(walk),
                "sneak ticks " + totalTicks(sneak) + " > walk ticks " + totalTicks(walk));
        int sprintActions = 0, sneakActions = 0, walkActions = 0;
        for (PathSegment s : sprint.path().segments()) if (s.action() != null) {
            assertEquals("SPRINT", s.action().params().get("mode"));
            sprintActions++;
        }
        for (PathSegment s : sneak.path().segments()) if (s.action() != null) {
            assertEquals("SNEAK", s.action().params().get("mode"));
            sneakActions++;
        }
        for (PathSegment s : walk.path().segments()) if (s.action() != null) {
            assertFalse(s.action().params().containsKey("mode"), "WALK action params unchanged");
            walkActions++;
        }
        assertTrue(sprintActions > 0 && sneakActions > 0 && walkActions > 0);
        // request accessor + withGoal preserves the mode
        PlannerRequest sprintReq = req(api, env, walkProfile(), MovementMode.SPRINT);
        assertEquals(MovementMode.SPRINT, sprintReq.mode());
        assertEquals(MovementMode.SPRINT, sprintReq.withGoal(new Vector3(3.5, 0, 0.5)).mode());
        // planOutput envelope and goal-resolved entry keep the mode
        PlanOutput out = api.planOutput(sprintReq);
        assertEquals(PlanStatus.SUCCESS, out.status(), "diagnostics=" + out.diagnostics());
        assertTrue(out.actions().size() > 0);
        for (Action a : out.actions()) assertEquals("SPRINT", a.params().get("mode"));
        GoalContext ctx = GoalContext.of(env, state(), 0f, 0L, walkProfile());
        PlanOutput goalOut = api.planOutput(sprintReq, new GoalSpec.WorldPosition(new Vector3(2.5, 0, 0.5)),
                ctx, 2L);
        assertEquals(PlanStatus.SUCCESS, goalOut.status(), "diagnostics=" + goalOut.diagnostics());
        assertNotNull(goalOut.resolvedGoal());
        for (Action a : goalOut.actions()) assertEquals("SPRINT", a.params().get("mode"));
    }

    @Test
    void invalidModesAreRejectedAtBuild() {
        EnvironmentSnapshot env = flat(false);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        assertThrows(IllegalArgumentException.class,
                () -> req(api, env, walkProfile(), MovementMode.SWIM));
        assertThrows(IllegalArgumentException.class, () -> api.request().mode(null));
        assertThrows(IllegalArgumentException.class,
                () -> req(api, env, MinecraftPlayerProfiles.standing(), MovementMode.SPRINT));
    }

    @Test
    void sneakModeWithStandingProfileCannotUseLowCeiling() {
        EnvironmentSnapshot env = flat(true);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PathResult standingSneak = api.plan(req(api, env, walkProfile(), MovementMode.SNEAK));
        assertTrue(standingSneak.status() != PathStatus.SUCCESS,
                "1.8 body with sneak mode must not pass the 1.5 ceiling: " + standingSneak.status());
        PathResult crouchedSneak = api.plan(req(api, env, sneakProfile(), MovementMode.SNEAK));
        assertEquals(PathStatus.SUCCESS, crouchedSneak.status(), "diagnostics=" + crouchedSneak.diagnostics());
    }
}
