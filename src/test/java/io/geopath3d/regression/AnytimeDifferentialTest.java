package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.planning.anytime.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-8: 100 fixed-seed random scenes for anytime + lifecycle invariants. */
class AnytimeDifferentialTest {
    private static final AABB B = AABB.of(0, -2, 0, 14, 8, 14);
    private static final long SEED = 20261221L;
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double a,double b,double c,double d,double e,double f){
        return new CollisionObject(id,new BoxShape(AABB.of(a,b,c,d,e,f)),Transform3D.IDENTITY);
    }

    @Test void hundredScenesAnytimeMonotoneAndValid() {
        Random rnd = new Random(SEED);
        int withSolution = 0;
        for (int trial = 0; trial < 100; trial++) {
            List<CollisionObject> obs = new ArrayList<>(); long id = 1;
            int n = 3 + rnd.nextInt(7);
            for (int i = 0; i < n; i++) {
                int x = 2 + rnd.nextInt(9), z = 2 + rnd.nextInt(9);
                double ox = x + rnd.nextDouble() * .5, oz = z + rnd.nextDouble() * .5;
                obs.add(box(id++, ox, 0, oz, ox + .8, 2, oz + .8));
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
            GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
            var req = api.request().start(new Vector3(1,0,1)).goal(new Vector3(12,0,12))
                    .profile(prof()).environment(env).grid(GridSpec.uniform(Vector3.ZERO, .5, B))
                    .algorithm(SearchAlgorithm.ASTAR).build();
            List<Double> costs = new ArrayList<>();
            AnytimePlanner ap = new AnytimePlanner(api, req, new int[]{5,20,60,150,400}, u -> costs.add(u.cost()));
            ap.runAll();
            // invariant: no cost regression
            for (int i = 1; i < costs.size(); i++) {
                assertTrue(costs.get(i) < costs.get(i-1) - 1e-9,
                        "trial " + trial + " cost regression: " + costs);
            }
            // invariant: best path always valid
            if (ap.currentBest() != null) {
                assertEquals(Path.ValidationStatus.VALID, ap.currentBest().validationStatus(),
                        "trial " + trial + " invalid best path");
                assertEquals(ap.currentBestCost(), costs.get(costs.size()-1), 1e-9);
                withSolution++;
            }
        }
        assertTrue(withSolution > 0);
    }

    @Test void hundredScenesNoFalsePathStatusContradiction() {
        Random rnd = new Random(SEED + 1);
        for (int trial = 0; trial < 100; trial++) {
            List<CollisionObject> obs = new ArrayList<>(); long id = 1;
            int n = 3 + rnd.nextInt(7);
            for (int i = 0; i < n; i++) {
                int x = 2 + rnd.nextInt(9), z = 2 + rnd.nextInt(9);
                double ox = x + rnd.nextDouble() * .5, oz = z + rnd.nextDouble() * .5;
                obs.add(box(id++, ox, 0, oz, ox + .8, 2, oz + .8));
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
            GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
            PathResult r = api.plan(api.request().start(new Vector3(1,0,1)).goal(new Vector3(12,0,12))
                    .profile(prof()).environment(env).grid(GridSpec.uniform(Vector3.ZERO, .5, B))
                    .algorithm(SearchAlgorithm.ASTAR).build());
            // invariant: status vs path/flags consistency
            if (r.path() != null) {
                assertTrue(r.solutionValidated(), "trial " + trial + " path present but not validated");
                assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
            }
            if (r.status() == PathStatus.PARTIAL) {
                assertFalse(r.searchCompleted(), "PARTIAL must not claim search completed");
                assertFalse(r.optimalityProven(), "PARTIAL must not claim optimality");
                assertNotNull(r.terminationReason());
            }
            if (r.status() == PathStatus.SUCCESS) {
                assertTrue(r.searchCompleted() && r.optimalityProven());
            }
            if (r.status() == PathStatus.NO_PATH || r.status() == PathStatus.BUDGET_EXCEEDED
                    || r.status() == PathStatus.CANCELLED) {
                assertNull(r.path(), "trial " + trial + " failure status must not carry validated path");
            }
        }
    }
}
