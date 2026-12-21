package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-8: search lifecycle semantics (PARTIAL, budget/cancel, result fields). */
class SearchLifecycleTest {
    private static final AABB B = AABB.of(0, -2, 0, 16, 8, 16);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double a,double b,double c,double d,double e,double f){
        return new CollisionObject(id,new BoxShape(AABB.of(a,b,c,d,e,f)),Transform3D.IDENTITY);
    }
    private static EnvironmentSnapshot dense() {
        List<CollisionObject> obs = new ArrayList<>(); long id = 1; Random rnd = new Random(7);
        for (int i = 0; i < 25; i++) {
            int xx = 2 + rnd.nextInt(12), zz = 2 + rnd.nextInt(12);
            double ox = xx + rnd.nextDouble() * .5;
            obs.add(box(id++, ox, rnd.nextInt(3), zz, ox + .8, 2, zz + .8));
        }
        return new EnvironmentSnapshot(1, obs, B);
    }
    private static PathResult run(EnvironmentSnapshot e, Vector3 s, Vector3 g, SearchBudget b, CancellationToken t) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        return api.plan(api.request().start(s).goal(g).profile(prof()).environment(e)
                .grid(GridSpec.uniform(Vector3.ZERO, .5, B)).algorithm(SearchAlgorithm.ASTAR)
                .budget(b).cancellation(t).build());
    }

    @Test void firstSolutionSurvivesBudgetExhaustionAsPartial() {
        EnvironmentSnapshot e = dense();
        Vector3 s = new Vector3(1,0,1), g = new Vector3(14,0,14);
        // 2880 collision budget: first solution found (~277 expansions) but budget hit before
        // optimality proof. 2881 is the full-search cost.
        PathResult partial = run(e, s, g,
                SearchBudget.of(60_000_000_000L, Integer.MAX_VALUE, 2880, Integer.MAX_VALUE, Integer.MAX_VALUE),
                CancellationToken.none());
        assertEquals(PathStatus.PARTIAL, partial.status(), partial.diagnostics().toString());
        assertNotNull(partial.path());
        assertEquals(Path.ValidationStatus.VALID, partial.path().validationStatus());
        assertTrue(partial.solutionValidated());
        assertFalse(partial.searchCompleted());
        assertFalse(partial.optimalityProven());
        assertNotNull(partial.terminationReason());
        assertTrue(partial.diagnostics().stream().anyMatch(d -> d.contains("optimality not proven")));
        assertTrue(partial.statistics().expandedNodes() > 0, "stats must survive PARTIAL");
    }

    @Test void fullBudgetReturnsSuccessWithOptimality() {
        EnvironmentSnapshot e = dense();
        Vector3 s = new Vector3(1,0,1), g = new Vector3(14,0,14);
        PathResult full = run(e, s, g, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, full.status());
        assertTrue(full.searchCompleted());
        assertTrue(full.optimalityProven());
        assertTrue(full.solutionValidated());
    }

    @Test void noFirstSolutionBudgetExhaustionIsFailure() {
        EnvironmentSnapshot e = dense();
        Vector3 s = new Vector3(1,0,1), g = new Vector3(14,0,14);
        // tiny expansion budget: no first solution at all
        PathResult r = run(e, s, g,
                SearchBudget.of(60_000_000_000L, 10, Integer.MAX_VALUE, Integer.MAX_VALUE, Integer.MAX_VALUE),
                CancellationToken.none());
        assertEquals(PathStatus.BUDGET_EXCEEDED, r.status());
        assertNull(r.path());
        assertFalse(r.solutionValidated());
    }

    @Test void cancelBeforeSearchIsCancelled() {
        CancellationToken token = new CancellationToken();
        token.cancel();
        PathResult r = run(dense(), new Vector3(1,0,1), new Vector3(14,0,14), SearchBudget.unlimited(), token);
        assertEquals(PathStatus.CANCELLED, r.status());
        assertNull(r.path());
    }

    @Test void alreadyValidResultSyncsRevision() {
        // Phase-8 bug: PathReplanner ALREADY_VALID returned the old path whose environmentRevision
        // stamp was stale -> default validate() would reject it. Must carry the new revision.
        EnvironmentSnapshot e1 = new EnvironmentSnapshot(1, List.of(), B);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        Path old = api.plan(api.request().start(new Vector3(1,0,1)).goal(new Vector3(14,0,14))
                .profile(prof()).environment(e1).grid(GridSpec.uniform(Vector3.ZERO, .5, B))
                .algorithm(SearchAlgorithm.ASTAR).build()).path();
        EnvironmentSnapshot e9 = new EnvironmentSnapshot(9, List.of(), B); // same geometry
        io.geopath3d.replan.PathReplanner rp = new io.geopath3d.replan.PathReplanner(ContactPolicy.ALLOW_TOUCHING,
                GridSpec.uniform(Vector3.ZERO, .5, B), SearchAlgorithm.ASTAR, SearchBudget.unlimited());
        var r = rp.replan(old, e9);
        assertEquals(io.geopath3d.replan.ReplanResult.Status.ALREADY_VALID, r.status());
        assertEquals(9, r.path().environmentRevision(), "returned path must carry current revision");
        assertTrue(api.validate(r.path(), e9), "default validate must accept the synced path");
    }

    @Test void partPathFactoryRejectsUnvalidatedPath() {
        Path raw = Path.of(List.of(new Vector3(0,0,0), new Vector3(1,0,0)), prof(), 1);
        assertThrows(IllegalArgumentException.class,
                () -> PathResult.partial(raw, new SearchStatistics(), 1, "x", List.of()));
    }
}
