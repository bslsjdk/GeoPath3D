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
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-8: anytime planning - monotone improving validated solutions, cancel, callback isolation. */
class AnytimePlannerTest {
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
    private static io.geopath3d.api.PlannerRequest req() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        return api.request().start(new Vector3(1,0,1)).goal(new Vector3(14,0,14))
                .profile(prof()).environment(dense()).grid(GridSpec.uniform(Vector3.ZERO, .5, B))
                .algorithm(SearchAlgorithm.ASTAR).build();
    }

    @Test void monotoneImprovementsAllValidated() {
        List<Double> costs = new ArrayList<>();
        AnytimePlanner ap = new AnytimePlanner(new GeoPath3D(ContactPolicy.ALLOW_TOUCHING), req(), new int[]{10,40,120,200,300,400},
                u -> costs.add(u.cost()));
        ap.runAll();
        assertTrue(ap.isFinished());
        assertNotNull(ap.currentBest());
        assertEquals(Path.ValidationStatus.VALID, ap.currentBest().validationStatus());
        // published costs strictly decreasing
        for (int i = 1; i < costs.size(); i++) {
            assertTrue(costs.get(i) < costs.get(i-1) - 1e-9,
                    "costs must strictly decrease: " + costs);
        }
        assertEquals(ap.currentBestCost(), costs.get(costs.size()-1), 1e-9);
    }

    @Test void noImprovementDoesNotRepublish() {
        AtomicInteger published = new AtomicInteger();
        // all budgets above full search -> same path every round; only first published
        AnytimePlanner ap = new AnytimePlanner(new GeoPath3D(ContactPolicy.ALLOW_TOUCHING), req(), new int[]{400,500,600,700}, u -> published.incrementAndGet());
        ap.runAll();
        assertEquals(1, published.get(), "same cost must not be republished");
    }

    @Test void cancelStopsAdvancing() {
        AnytimePlanner ap = new AnytimePlanner(new GeoPath3D(ContactPolicy.ALLOW_TOUCHING), req(), new int[]{10,40,120,400}, null);
        ap.advance();
        ap.cancel();
        assertTrue(ap.cancelled());
        assertTrue(ap.isFinished());
        Path before = ap.currentBest();
        assertFalse(ap.advance(), "advance after cancel returns false");
        assertEquals(before, ap.currentBest());
    }

    @Test void throwingCallbackIsIsolated() {
        AnytimePlanner ap = new AnytimePlanner(new GeoPath3D(ContactPolicy.ALLOW_TOUCHING), req(), new int[]{10,40,120,400},
                u -> { throw new IllegalStateException("boom"); });
        assertDoesNotThrow(() -> ap.runAll());
        assertNotNull(ap.currentBest());
        assertFalse(ap.callbackErrors().isEmpty());
        assertTrue(ap.callbackErrors().get(0).contains("boom"));
    }

    @Test void emptyBestWhenNothingFound() {
        AnytimePlanner ap = new AnytimePlanner(new GeoPath3D(ContactPolicy.ALLOW_TOUCHING), req(), new int[]{1,1,1}, null);
        ap.runAll();
        assertNull(ap.currentBest());
        assertTrue(Double.isInfinite(ap.currentBestCost()));
    }
}
