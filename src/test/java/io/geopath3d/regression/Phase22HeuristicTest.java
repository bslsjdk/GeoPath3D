package io.geopath3d.regression;

import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22: the action-mode heuristic must be a tick lower bound. A* must return the same
 * action cost as Dijkstra (which has h=0) on the same scenario; a heuristic that overestimates
 * would stop early and return a longer path.
 */
class Phase22HeuristicTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static PathResult plan(Phase21Fixture.Env env, Vector3 start, Vector3 goal, SearchAlgorithm alg) {
        GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        var snap = env.world().snapshot();
        var grid = GridSpec.uniform(new Vector3(-16, F - 2, -16), 0.5, snap.worldBounds());
        PlannerRequest req = engine.request().start(start).goal(goal).profile(PROFILE)
                .environment(snap).grid(grid).algorithm(alg)
                .budget(SearchBudget.unlimited()).build();
        return engine.plan(req);
    }

    private static double actionCost(PathResult r) {
        double c = 0;
        for (var s : r.path().segments()) c += s.action().cost();
        return c;
    }

    private static void sameCost(Phase21Fixture.Env env, Vector3 start, Vector3 goal, String label) {
        PathResult a = plan(env, start, goal, SearchAlgorithm.ASTAR);
        PathResult d = plan(env, start, goal, SearchAlgorithm.DIJKSTRA);
        assertTrue(a.success(), label + " A*: " + a.status());
        assertTrue(d.success(), label + " Dijkstra: " + d.status());
        assertEquals(actionCost(d), actionCost(a), 1e-9,
                label + ": A* tick cost must equal Dijkstra cost (heuristic must not overestimate)");
        assertEquals(d.path().goal(), a.path().goal(), label + ": same real goal");
    }

    @Test void flatWalkMatchesDijkstra() {
        sameCost(new Phase21Fixture.Env().floor(), new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5), "flat");
    }

    @Test void stairsMatchesDijkstra() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 2);
        env.box(-2, F, 2, 2, F + 1.0, 3);
        env.box(-2, F, 3, 2, F + 1.5, 4);
        sameCost(env, new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.5, 3.5), "stairs");
    }

    @Test void jumpMatchesDijkstra() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 4);
        sameCost(env, new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 2.5), "jump");
    }

    @Test void obstacleDetourMatchesDijkstra() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 2, 2, F + 2, 3);
        sameCost(env, new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), "obstacle");
    }
}
