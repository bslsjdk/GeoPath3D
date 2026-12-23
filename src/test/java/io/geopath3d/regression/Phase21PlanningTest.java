package io.geopath3d.regression;

import io.geopath3d.action.ActionKind;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-21: planning with the unified action model (profile with motion parameters) attaches
 * real validated actions to the path segments; planning stairs and jumps works end to end and
 * the legacy profile keeps the old straight-line behaviour.
 */
class Phase21PlanningTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile ACTION_PROFILE = Phase21Fixture.profile(P);

    private static PathResult plan(Phase21Fixture.Env env, MovementProfile profile,
                                   Vector3 start, Vector3 goal, double resolution) {
        GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        var envSnap = env.world().snapshot();
        var grid = GridSpec.uniform(new Vector3(-16, F - 2, -16), resolution, envSnap.worldBounds());
        PlannerRequest req = engine.request().start(start).goal(goal).profile(profile)
                .environment(envSnap).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                .budget(SearchBudget.unlimited()).build();
        return engine.plan(req);
    }

    @Test void flatPathCarriesWalkActionsAndValidates() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        PathResult r = plan(env, ACTION_PROFILE, new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        Path p = r.path();
        assertTrue(p.segments().size() > 0);
        for (PathSegment s : p.segments()) {
            assertTrue(s.hasAction(), "every action-model segment must carry an action");
            assertTrue(s.action().isMacroBoundary());
            assertEquals(ActionKind.WALK, s.action().kind(), "flat path is all WALK");
        }
        assertEquals(new Vector3(0.5, F, 0.5), p.waypoints().get(0));
        // the action path ends at the physically validated landing within the generator tolerance
        assertTrue(p.goal().distance(new Vector3(4.5, F, 0.5)) <= 0.4, "goal=" + p.goal());
        assertTrue(new PathValidator(env.world()).validate(p).valid());
    }

    @Test void stairsArePlannedWithStepUpActions() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 2);
        env.box(-2, F, 2, 2, F + 1.0, 3);
        env.box(-2, F, 3, 2, F + 1.5, 4);
        Vector3 start = new Vector3(0.5, F, 0.5);
        Vector3 goal = new Vector3(0.5, F + 1.5, 3.5);
        PathResult r = plan(env, ACTION_PROFILE, start, goal, 0.5);
        assertTrue(r.success(), "stairs plan failed: " + r.status());
        Path p = r.path();
        boolean anyStepUp = false;
        for (PathSegment s : p.segments()) {
            assertNotNull(s.action());
            if (s.action().kind() == ActionKind.STEP_UP) anyStepUp = true;
        }
        assertTrue(anyStepUp, "stairs must contain STEP_UP actions");
        assertTrue(new PathValidator(env.world()).validate(p).valid());
        assertEquals(F + 1.5, p.goal().y(), 0.05);
    }

    @Test void jumpOntoPlatformIsPlanned() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 2);
        env.box(-2, F, 2, 2, F + 1.0, 4);
        Vector3 start = new Vector3(0.5, F, 0.5);
        Vector3 goal = new Vector3(0.5, F + 1.0, 2.5);
        PathResult r = plan(env, ACTION_PROFILE, start, goal, 0.5);
        assertTrue(r.success(), "jump plan failed: " + r.status());
        Path p = r.path();
        boolean anyJump = false;
        for (PathSegment s : p.segments()) {
            assertNotNull(s.action());
            if (s.action().kind() == ActionKind.JUMP) anyJump = true;
        }
        assertTrue(anyJump, "a one-block platform needs a JUMP action");
        assertTrue(new PathValidator(env.world()).validate(p).valid());
    }

    @Test void legacyProfileHasNoActionsAndStillWorks() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        MovementProfile legacy = Phase21Fixture.profile(null);
        PathResult r = plan(env, legacy, new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0.5);
        assertTrue(r.success(), "legacy plan failed: " + r.status());
        for (PathSegment s : r.path().segments()) assertFalse(s.hasAction());
    }

    @Test void unreachableGapIsRejected() {
        Phase21Fixture.Env env = new Phase21Fixture.Env();
        env.box(-2, F - 1, -2, 2, F, 1);                   // floor ends at z=1
        env.box(-2, F - 1, 3, 2, F, 6);                    // separate floor 2 blocks away
        PathResult r = plan(env, ACTION_PROFILE, new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 4.5), 0.5);
        assertFalse(r.success(), "a 2-block gap is not jumpable");
    }
}
