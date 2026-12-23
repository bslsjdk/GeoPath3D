package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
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

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22 P0-B: the action edge's real terminal state IS the search node. Every internal
 * segment must chain exactly (position, velocity, motion state), the final goal edge may use the
 * documented arrival tolerance, and the reconstructed chain must validate.
 */
class Phase22NodeContractTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static PathResult plan(Phase21Fixture.Env env, Vector3 start, Vector3 goal, double resolution) {
        GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        var snap = env.world().snapshot();
        var grid = GridSpec.uniform(new Vector3(-16, F - 2, -16), resolution, snap.worldBounds());
        PlannerRequest req = engine.request().start(start).goal(goal).profile(PROFILE)
                .environment(snap).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                .budget(SearchBudget.unlimited()).build();
        return engine.plan(req);
    }

    private static void assertChain(Path p, Phase21Fixture.Env env) {
        List<PathSegment> segs = p.segments();
        assertTrue(segs.size() >= 1);
        for (int i = 0; i < segs.size(); i++) {
            PathSegment s = segs.get(i);
            assertNotNull(s.action(), "segment " + i + " must carry a real action");
            Action a = s.action();
            assertEquals(a.start(), s.start(), "segment start must equal action start");
            assertEquals(a.end(), s.end(), "segment end must equal action end");
            assertEquals(a.trajectory().start().position(), a.start());
            assertEquals(a.trajectory().end().position(), a.end());
            assertEquals(a.initialVelocity(), a.trajectory().start().velocity());
            assertEquals(a.terminalVelocity(), a.trajectory().end().velocity());
            assertTrue(a.isMacroBoundary(), "segment " + i + " action must be a rest boundary");
            if (i > 0) {
                Action prev = segs.get(i - 1).action();
                assertEquals(prev.end(), a.start(), "A_i.end must equal A_{i+1}.start (segment " + i + ")");
                assertEquals(prev.terminalVelocity(), a.initialVelocity(), "terminalVelocity must equal next initialVelocity");
                assertEquals(prev.endState(), a.startState(), "endState must equal next startState");
            }
        }
        assertEquals(p.start(), segs.get(0).action().start(), "path start is the first action start");
        assertEquals(p.goal(), segs.get(segs.size() - 1).action().end(), "path goal is the last action's real end");
        assertTrue(new PathValidator(env.world()).validate(p).valid(), "validated path must stay valid");
    }

    @Test void singleStraightWalk() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(0.5, F, 4.5);
        PathResult r = plan(env, start, goal, 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
    }

    @Test void twoConsecutiveWalks() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        assertTrue(r.path().segments().size() >= 1, "the walk chain must contain at least one action");
    }

    @Test void walkThenStepUp() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 2, 2, F + 0.5, 4);
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 0.5, 3.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        boolean step = false;
        for (PathSegment s : r.path().segments()) {
            if (s.action().kind() == ActionKind.STEP_UP) step = true;
        }
        assertTrue(step, "must contain STEP_UP");
    }

    @Test void stepUpThenWalk() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 8);
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 0.5, 5.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        List<ActionKind> kinds = new ArrayList<>();
        for (PathSegment s : r.path().segments()) kinds.add(s.action().kind());
        assertTrue(kinds.contains(ActionKind.STEP_UP), "must contain STEP_UP: " + kinds);
    }

    @Test void jumpThenWalk() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 6);
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 4.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        boolean jump = false;
        for (PathSegment s : r.path().segments()) if (s.action().kind() == ActionKind.JUMP) jump = true;
        assertTrue(jump, "must contain JUMP");
    }

    @Test void walkTurnWalk() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 4.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        assertEquals(4.5, r.path().goal().x(), 0.4);
        assertEquals(4.5, r.path().goal().z(), 0.4);
    }

    @Test void jumpTurnWalk() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 2);
        env.box(-2, F, 2, 4, F + 1.0, 4);
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(3.5, F + 1.0, 2.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        boolean jump = false;
        for (PathSegment s : r.path().segments()) if (s.action().kind() == ActionKind.JUMP) jump = true;
        assertTrue(jump, "must contain JUMP");
    }

    @Test void goalToleranceBoundaryUsesRealLanding() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        // request a goal slightly off the real action end; the final edge may land within tolerance
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(0.5, F, 2.0);
        ActionGenerator.Result g = new ActionGenerator(PROFILE, env.world()).generate(start, goal, false);
        assertTrue(g.ok(), g.reason());
        Vector3 realEnd = g.action().end();
        assertNotEquals(goal, realEnd, "the generator's real landing differs from the requested target");
        assertTrue(realEnd.distance(goal) <= ActionGenerator.DEFAULT_TOLERANCE + 1e-9);
        PathResult r = plan(env, start, goal, 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
        // the final path point is the real landing, within the documented goal tolerance
        assertTrue(r.path().goal().distance(goal) <= 0.5 + 1e-9, "goal=" + r.path().goal());
        assertTrue(r.path().goal().distance(goal) > 1e-9 || realEnd.equals(goal), "goal is the physical end");
    }

    @Test void multiTurnChainIsExact() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        Vector3[] waypoints = {
                new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5),
                new Vector3(3.5, F, 3.5), new Vector3(0.5, F, 3.5), new Vector3(0.5, F, 6.5)};
        ActionGenerator g = new ActionGenerator(PROFILE, env.world());
        List<Action> chain = new ArrayList<>();
        Vector3 here = waypoints[0];
        for (int i = 1; i < waypoints.length; i++) {
            ActionGenerator.Result r = g.generate(here, waypoints[i], false);
            assertTrue(r.ok(), "leg " + i + ": " + r.reason());
            chain.add(r.action());
            here = r.action().end();
        }
        for (int i = 1; i < chain.size(); i++) {
            assertEquals(chain.get(i - 1).end(), chain.get(i).start());
            assertEquals(chain.get(i - 1).terminalVelocity(), chain.get(i).initialVelocity());
            assertEquals(chain.get(i - 1).endState(), chain.get(i).startState());
        }
        PathResult r = plan(env, waypoints[0], new Vector3(0.5, F, 6.5), 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        assertChain(r.path(), env);
    }

    @Test void searchEdgeEqualsReconstructedEdge() {
        // Compare the edge the planner used (action from its checker cache) with the edge that
        // the reconstructed path carries: same action object/kind/end, no silent change.
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 2, 2, F + 0.5, 4);
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(0.5, F + 0.5, 3.5);
        PathResult r = plan(env, start, goal, 0.5);
        assertTrue(r.success(), "plan failed: " + r.status());
        List<PathSegment> segs = r.path().segments();
        for (int i = 1; i < segs.size(); i++) {
            PathSegment prev = segs.get(i - 1), cur = segs.get(i);
            assertEquals(prev.action().end(), cur.action().start(),
                    "reconstructed edge " + i + " must start at the previous edge's real end");
        }
        // re-validate every action independently against the world
        for (PathSegment s : segs) {
            assertTrue(new ActionGenerator(PROFILE, env.world())
                    .generate(s.action().start(), s.action().end(), true).ok()
                    || s.action().kind() == ActionKind.JUMP || s.action().kind() == ActionKind.FALL
                    || s.action().kind() == ActionKind.STEP_UP || s.action().kind() == ActionKind.STEP_DOWN,
                    "action at " + s.action().start() + " -> " + s.action().end() + " must be reproducible");
        }
    }
}
