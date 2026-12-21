package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-4: OPEN heap invariant tests, including PUBLIC API DEFAULTS (phase-3 P0 gap). */
class OpenInvariantTest {
    private static final AABB B = AABB.of(0, -2, 0, 24, 12, 24);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double x0,double y0,double z0,double x1,double y1,double z1){
        return new CollisionObject(id,new BoxShape(AABB.of(x0,y0,z0,x1,y1,z1)),Transform3D.IDENTITY);
    }
    /** Uses the PUBLIC API with DEFAULT parameters (no useOctile=false override). */
    private static PathResult planViaPublicApi(EnvironmentSnapshot env, Vector3 s, Vector3 g, SearchAlgorithm alg) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PlannerRequest req = api.request().start(s).goal(g).profile(prof()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, B))
                .algorithm(alg)
                .budget(SearchBudget.of(60_000_000_000L, 2_000_000, 200_000_000, 2_000_000, 2_000_000))
                .build(); // default useOctile=true, default budget
        return api.plan(req);
    }

    @Test void publicDefaultAstarMatchesDijkstraAcrossRandomObstacleFields() {
        Random rnd = new Random(20261221L);
        int compared = 0;
        for (int trial = 0; trial < 12; trial++) {
            List<CollisionObject> obs = new ArrayList<>();
            long id = 1;
            for (int i = 0; i < 14; i++) {
                int x = 4 + rnd.nextInt(14), y = rnd.nextInt(3), z = 4 + rnd.nextInt(14);
                double ox = x + rnd.nextDouble() * 0.5;
                obs.add(box(id++, ox, y, z, ox + 1, y + 1, z + 1));
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
            Vector3 s = new Vector3(1, 0, 1), g = new Vector3(20, 0, 20);
            PathResult a = planViaPublicApi(env, s, g, SearchAlgorithm.ASTAR);
            PathResult d = planViaPublicApi(env, s, g, SearchAlgorithm.DIJKSTRA);
            assertEquals(a.status(), d.status(), "trial " + trial + " status mismatch");
            if (a.success()) {
                assertEquals(d.path().totalLength(), a.path().totalLength(), 1e-9,
                        "trial " + trial + ": A* (public default) must match Dijkstra optimal length");
                compared++;
            }
        }
        assertTrue(compared > 0, "expected at least some successful comparable trials");
    }

    @Test void equalFCasesStayDeterministic() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 s = new Vector3(2, 0, 2), g = new Vector3(18, 0, 18);
        PathResult r1 = planViaPublicApi(env, s, g, SearchAlgorithm.ASTAR);
        PathResult r2 = planViaPublicApi(env, s, g, SearchAlgorithm.ASTAR);
        assertEquals(PathStatus.SUCCESS, r1.status());
        assertEquals(r1.path().totalLength(), r2.path().totalLength(), 0.0);
        assertEquals(r1.path().waypoints(), r2.path().waypoints(), "same f must yield deterministic path");
    }

    @Test void startEqualsGoalAndUnreachableGoal() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 p = new Vector3(3, 0, 3);
        assertEquals(PathStatus.SUCCESS, planViaPublicApi(env, p, p, SearchAlgorithm.ASTAR).status());
        // full wall -> unreachable
        EnvironmentSnapshot wall = new EnvironmentSnapshot(2,
                List.of(box(1, 12, -1, 0, 13, 10, 24)), B);
        PathResult r = planViaPublicApi(wall, new Vector3(2, 0, 2), new Vector3(20, 0, 20), SearchAlgorithm.ASTAR);
        assertEquals(PathStatus.NO_PATH, r.status());
    }

    @Test void repeatedGImprovementsProduceValidPath() {
        // Many obstacles force frequent g improvements (multiple re-entries per node).
        List<CollisionObject> obs = new ArrayList<>();
        long id = 1;
        for (int x = 4; x < 20; x += 2)
            for (int z = 4; z < 20; z += 3)
                obs.add(box(id++, x, 0, z, x + 0.6, 2, z + 0.6));
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
        PathResult r = planViaPublicApi(env, new Vector3(1, 0, 1), new Vector3(20, 0, 20), SearchAlgorithm.ASTAR);
        assertEquals(PathStatus.SUCCESS, r.status(), r.diagnostics().toString());
        assertTrue(r.statistics().expandedNodes() > 0);
        assertEquals(io.geopath3d.path.Path.ValidationStatus.VALID, r.path().validationStatus());
    }
}
