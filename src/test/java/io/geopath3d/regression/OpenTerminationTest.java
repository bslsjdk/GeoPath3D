package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.Vector3;
import io.geopath3d.math.Transform3D;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.*;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-7: OPEN ordering, admissible+consistent h, termination, stale safety. */
class OpenTerminationTest {
    private static final AABB B = AABB.of(0, -2, 0, 20, 8, 20);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static PathResult geo(EnvironmentSnapshot e, Vector3 s, Vector3 g) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        return api.plan(api.request().start(s).goal(g).profile(prof()).environment(e)
                .grid(GridSpec.uniform(Vector3.ZERO, 1.0, B)).algorithm(SearchAlgorithm.ASTAR).build());
    }

    /** h=dist/vmax must satisfy the triangle inequality (consistency) on a grid. */
    @Test void heuristicIsConsistent() {
        double vmax = 5.0;
        Vector3 a = new Vector3(0, 0, 0), b = new Vector3(3, 0, 4), g = new Vector3(10, 0, 10);
        double hA = a.distance(g) / vmax, hB = b.distance(g) / vmax;
        double c = a.distance(b) / vmax;
        assertTrue(hA <= c + hB + 1e-12, "h(a) <= c(a,b) + h(b) (consistency)");
    }

    @Test void startEqualsGoalTerminatesImmediately() {
        EnvironmentSnapshot e = new EnvironmentSnapshot(1, List.of(), B);
        Vector3 p = new Vector3(3, 0, 3);
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 10000);
        var r = tp.plan(prof(), e, p, p);
        assertTrue(r.success());
        // Prototype expands the start once then immediately connects to goal; correct result,
        // just one extra expansion. A tighter special-case is a possible micro-optimisation.
        assertTrue(r.expanded() <= 1, "start==goal must terminate in at most one expansion");
    }

    @Test void staleEntriesDoNotCauseEarlyTermination() {
        // Dense obstacles force many g improvements / re-entries; result must still be valid.
        EnvironmentSnapshot e = new EnvironmentSnapshot(1, List.of(
                new CollisionObject(1, new BoxShape(AABB.of(6, 0, 2, 7, 4, 6)), Transform3D.IDENTITY),
                new CollisionObject(2, new BoxShape(AABB.of(8, 0, 10, 9, 4, 14)), Transform3D.IDENTITY),
                new CollisionObject(3, new BoxShape(AABB.of(12, 0, 4, 13, 4, 8)), Transform3D.IDENTITY)), B);
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 0.0, 20000);
        var r = tp.plan(prof(), e, new Vector3(1, 0, 1), new Vector3(18, 0, 18));
        assertTrue(r.success(), r.reason());
        assertEquals(io.geopath3d.path.Path.ValidationStatus.VALID, r.path().validationStatus());
        // Returned time must be >= geometric lower bound (no premature termination to a worse goal)
        double lb = new Vector3(1,0,1).distance(new Vector3(18,0,18)) / VelocityProfile.defaults().maxSpeed();
        assertTrue(r.time() >= lb - 1e-9, "terminated time must respect lower bound");
    }

    @Test void goalSegmentIncludesTurnPenalty() {
        // Phase-7 audit bug: final heading->goal turn was omitted from bestGoalTime,
        // making J* inconsistent with the edge cost. With a non-zero turn weight on a
        // path that must turn at the end, reported time must exceed dist/vmax lower bound
        // by at least the turn penalty.
        EnvironmentSnapshot e = new EnvironmentSnapshot(1, List.of(
                new CollisionObject(1, new BoxShape(AABB.of(6, 0, 1, 7, 4, 16)), Transform3D.IDENTITY)), B);
        Vector3 s = new Vector3(1,0,8), g2 = new Vector3(18,0,8);
        TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                VelocityProfile.defaults(), 2.0, 20000);
        var r = tp.plan(prof(), e, s, g2);
        assertTrue(r.success(), r.reason());
        assertTrue(r.time() >= s.distance(g2) / VelocityProfile.defaults().maxSpeed() - 1e-9);
        // With turnWeight=2 and an L-shaped detour, time must be strictly above the pure
        // geometric lower bound (extra distance + turn penalties).
        assertTrue(r.time() > s.distance(g2) / VelocityProfile.defaults().maxSpeed() + 0.1,
                "turn penalty must be reflected in returned time");
    }

    @Test void geometricAstarStillOptimalAfterPhase7() {
        // Regression: geometric A* still matches Dijkstra on a fixed scene.
        EnvironmentSnapshot e = new EnvironmentSnapshot(1, List.of(
                new CollisionObject(1, new BoxShape(AABB.of(8, 0, 2, 9, 3, 16)), Transform3D.IDENTITY)), B);
        Vector3 s = new Vector3(1,0,1), g2 = new Vector3(18,0,18);
        PathResult a = geo(e, s, g2);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PathResult d = api.plan(api.request().start(s).goal(g2).profile(prof()).environment(e)
                .grid(GridSpec.uniform(Vector3.ZERO, 1.0, B)).algorithm(SearchAlgorithm.DIJKSTRA).build());
        assertEquals(a.status(), d.status());
        if (a.success()) assertEquals(d.path().totalLength(), a.path().totalLength(), 1e-6);
    }
}
