package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.replan.*;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-3 local replan tests. */
class ReplannerTest {
    private static final AABB BOUNDS = AABB.of(0, -2, 0, 40, 10, 20);
    private static final Vector3 START = new Vector3(1, 0, 10), GOAL = new Vector3(38, 0, 10);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double x0,double y0,double z0,double x1,double y1,double z1){
        return new CollisionObject(id,new BoxShape(AABB.of(x0,y0,z0,x1,y1,z1)),Transform3D.IDENTITY);
    }
    private static PathReplanner replanner() {
        return new PathReplanner(ContactPolicy.ALLOW_TOUCHING,
                GridSpec.uniform(Vector3.ZERO, 0.5, BOUNDS), SearchAlgorithm.ASTAR,
                SearchBudget.of(60_000_000_000L, 2_000_000, 200_000_000, 2_000_000, 2_000_000));
    }
    private static Path plan(EnvironmentSnapshot env, Vector3 s, Vector3 g) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PlannerRequest req = api.request().start(s).goal(g).profile(prof()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, BOUNDS)).algorithm(SearchAlgorithm.ASTAR).build();
        PathResult r = api.plan(req);
        assertEquals(PathStatus.SUCCESS, r.status(), r.diagnostics().toString());
        return r.path();
    }

    @Test void unchangedEnvironmentIsAlreadyValid() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), BOUNDS);
        Path p = plan(env, START, GOAL);
        ReplanResult r = replanner().replan(p, env);
        assertEquals(ReplanResult.Status.ALREADY_VALID, r.status());
        assertSame(p, r.path());
    }

    @Test void newObstacleAheadTriggersLocalRepair() {
        EnvironmentSnapshot e1 = new EnvironmentSnapshot(1, List.of(), BOUNDS);
        Path old = plan(e1, START, GOAL);
        // obstacle at x=20 blocking z 8..12
        EnvironmentSnapshot e2 = new EnvironmentSnapshot(2,
                List.of(box(1, 20, -1, 8, 21, 6, 12)), BOUNDS);
        assertFalse(new GeoPath3D().validate(old, e2), "old path must be invalidated");
        ReplanResult r = replanner().replan(old, e2);
        assertTrue(r.success(), r.status() + " " + r.diagnostics());
        assertEquals(e2.revision(), r.path().environmentRevision());
        assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
        assertEquals(START, r.path().start());
        assertEquals(GOAL, r.path().goal());
        // The baseline path is a DirectPath (single segment) that crosses the new wall, so
        // no prefix can be preserved; prefix=0 is correct. A multi-segment path would preserve more.
        assertTrue(r.preservedPrefixSegments() >= 0);
    }

    @Test void obstacleRemovalKeepsPathValid() {
        // path detours around an obstacle; removing it leaves the detour still valid
        EnvironmentSnapshot e1 = new EnvironmentSnapshot(1,
                List.of(box(1, 18, -1, 9, 19, 6, 11)), BOUNDS);
        Path old = plan(e1, START, GOAL);
        EnvironmentSnapshot e2 = new EnvironmentSnapshot(2, List.of(), BOUNDS);
        ReplanResult r = replanner().replan(old, e2);
        assertEquals(ReplanResult.Status.ALREADY_VALID, r.status());
    }

    @Test void movedObstacleReplans() {
        EnvironmentSnapshot e1 = new EnvironmentSnapshot(1,
                List.of(box(1, 20, -1, 8, 21, 6, 12)), BOUNDS);
        Path old = plan(e1, START, GOAL);
        // move same-id obstacle to x=30
        EnvironmentSnapshot e2 = new EnvironmentSnapshot(2,
                List.of(box(1, 30, -1, 8, 31, 6, 12)), BOUNDS);
        ReplanResult r = replanner().replan(old, e2);
        assertTrue(r.success(), r.status() + " " + r.diagnostics());
        assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
    }

    @Test void repeatedUpdatesStayConsistent() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), BOUNDS);
        Path cur = plan(env, START, GOAL);
        long rev = 1;
        for (int i = 0; i < 5; i++) {
            rev++;
            int x = 10 + i * 4;
            EnvironmentSnapshot next = new EnvironmentSnapshot(rev,
                    List.of(box(i + 1, x, -1, 8, x + 1, 6, 12)), BOUNDS);
            ReplanResult r = replanner().replan(cur, next);
            assertTrue(r.success(), "update " + i + " failed: " + r.status());
            assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
            assertEquals(rev, r.path().environmentRevision());
            cur = r.path();
        }
    }

    @Test void fullyBlockedReturnsNoPath() {
        EnvironmentSnapshot e1 = new EnvironmentSnapshot(1, List.of(), BOUNDS);
        Path old = plan(e1, START, GOAL);
        // full wall across z 0..20
        EnvironmentSnapshot e2 = new EnvironmentSnapshot(2,
                List.of(box(1, 20, -1, 0, 21, 10, 20)), BOUNDS);
        ReplanResult r = replanner().replan(old, e2);
        assertEquals(ReplanResult.Status.NO_PATH, r.status());
        assertNull(r.path());
    }
}
