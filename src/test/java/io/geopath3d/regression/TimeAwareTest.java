package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-6: time-aware planner prototype + comparison with existing geometric A*. */
class TimeAwareTest {
    private static final AABB B = AABB.of(0, -2, 0, 20, 8, 20);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double a,double b,double c,double d,double e,double f){
        return new CollisionObject(id,new BoxShape(AABB.of(a,b,c,d,e,f)),Transform3D.IDENTITY);
    }
    private static io.geopath3d.planning.PathResult geoAstar(EnvironmentSnapshot env, Vector3 s, Vector3 g) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        return api.plan(api.request().start(s).goal(g).profile(prof()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 1.0, B)).algorithm(SearchAlgorithm.ASTAR).build());
    }

    @Test void openSpaceTimeAwareMatchesGeometric() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 s = new Vector3(1, 0, 1), g = new Vector3(15, 0, 1);
        var geo = geoAstar(env, s, g);
        assertEquals(PathStatus.SUCCESS, geo.status());
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 10000);
        var time = tp.plan(prof(), env, s, g);
        assertTrue(time.success(), time.reason());
        assertEquals(Path.ValidationStatus.VALID, time.path().validationStatus());
        // straight corridor: both should pick essentially the same length
        assertEquals(geo.path().totalLength(), time.path().totalLength(), 2.0);
    }

    @Test void heuristicNeverOverestimates() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 s = new Vector3(1, 0, 1), g = new Vector3(15, 0, 15);
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 10000);
        var time = tp.plan(prof(), env, s, g);
        assertTrue(time.success(), time.reason());
        double lowerBound = s.distance(g) / VelocityProfile.defaults().maxSpeed();
        assertTrue(time.time() >= lowerBound - 1e-9,
                "heuristic (dist/vmax) must not overestimate actual time: " + lowerBound + " vs " + time.time());
    }

    @Test void turnPenaltyChangesPreference() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 s = new Vector3(1, 0, 1), g = new Vector3(15, 0, 15);
        TimeAwarePlanner noTurn = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 10000);
        TimeAwarePlanner heavyTurn = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 5.0, 10000);
        var a = noTurn.plan(prof(), env, s, g);
        var b = heavyTurn.plan(prof(), env, s, g);
        assertTrue(a.success()); assertTrue(b.success());
        assertTrue(b.time() >= a.time(), "higher turn weight must not reduce reported time");
    }

    @Test void blockedGoalReturnsFailure() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(2,
                List.of(box(1, 10, -1, 0, 11, 8, 20)), B);
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 3000);
        var time = tp.plan(prof(), env, new Vector3(1, 0, 1), new Vector3(18, 0, 10));
        assertFalse(time.success());
        assertNull(time.path());
    }
}
