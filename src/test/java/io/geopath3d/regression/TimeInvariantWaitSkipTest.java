package io.geopath3d.regression;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.EnvironmentMotionQuery;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-42: time-invariant obstacles (zero velocity, zero prediction error, inside validity)
 * skip WAIT transitions in the temporal planners; moving/unknown obstacles keep them.
 */
class TimeInvariantWaitSkipTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot flat() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -4; x <= 6; x++) for (int z = -4; z <= 4; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 70; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, 62, -8, 8, 72, 8), new SurfacePropertyMap(surf));
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(player(), P, new SnapshotMotionQuery(snap), true);
    }

    private static ConstantVelocityObstacle obstacle(Vector3 velocity, double errorRate) {
        return new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(3.5, F, 3.5)), velocity, 0, 600, errorRate);
    }

    @Test
    void timeInvariantSemantics() {
        ConstantVelocityObstacle still = obstacle(Vector3.ZERO, 0.0);
        assertTrue(still.isTimeInvariant(0, 600));
        assertTrue(still.isTimeInvariant(5, 5));
        assertFalse(still.isTimeInvariant(-1, 10), "outside validity start");
        assertFalse(still.isTimeInvariant(0, 601), "outside validity end");
        assertFalse(still.isTimeInvariant(10, 5), "inverted interval");
        assertFalse(still.isTimeInvariant(Double.NaN, 10));
        assertFalse(obstacle(new Vector3(0.1, 0, 0), 0.0).isTimeInvariant(0, 600), "moving obstacle");
        assertFalse(obstacle(Vector3.ZERO, 0.01).isTimeInvariant(0, 600), "growing error envelope");
        DynamicObstacle custom = new DynamicObstacle() {
            @Override public long id() { return 99; }
            @Override public Shape3D shape() { return still.shape(); }
            @Override public Transform3D transformAt(double time) { return still.transformAt(time); }
            @Override public AABB boundsOver(double t0, double t1) { return still.boundsOver(t0, t1); }
            @Override public double validFrom() { return 0; }
            @Override public double validTo() { return 600; }
            @Override public double errorAt(double time) { return 0; }
        };
        assertFalse(custom.isTimeInvariant(0, 600), "unknown/custom obstacles keep time-expanded search");
    }

    @Test
    void staticObstacleSkipsWaitTransitionsInBothTemporalPlanners() {
        EnvironmentSnapshot snap = flat();
        CollisionWorld cw = new CollisionWorld(snap);
        MovementProfile profile = profile(snap);
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(4.5, F, 0.5);
        List<DynamicObstacle> staticObs = List.of(obstacle(Vector3.ZERO, 0.0));

        var checker = new ActionMotionChecker(cw, profile, true);
        var withWait = new CompactTemporalActionPlanner(checker, profile, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR, 12000, 60, 5, 0.2, true));
        var rWait = withWait.plan(start, goal, 0, staticObs, 600);
        assertTrue(rWait.success(), "compact static-obstacle plan: " + rWait.reason());
        assertEquals(0, rWait.stats().waitTransitions(), "static obstacle must not generate WAIT edges");
        var checker2 = new ActionMotionChecker(cw, profile, true);
        var withoutWait = new CompactTemporalActionPlanner(checker2, profile, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR, 12000, 60, 5, 0.2, false));
        var rNoWait = withoutWait.plan(start, goal, 0, staticObs, 600);
        assertTrue(rNoWait.success());
        assertEquals(rNoWait.arrivalTick(), rWait.arrivalTick(), "collapsed plan matches allowWait=false");
        assertEquals(rNoWait.stats().expanded(), rWait.stats().expanded());
        assertEquals(0, rWait.timedPath().waitTicks());

        var ref = new TemporalActionPlanner(new ActionMotionChecker(cw, profile, true), profile, snap,
                new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 12000, 60, 5, 0.2, true));
        var rRef = ref.plan(start, goal, 0, staticObs, 600);
        assertTrue(rRef.success(), "reference static-obstacle plan: " + rRef.reason());
        assertEquals(0, rRef.stats().waitTransitions(), "reference planner also skips WAIT for static obstacles");
    }

    @Test
    void movingObstacleKeepsWaitTransitions() {
        EnvironmentSnapshot snap = flat();
        CollisionWorld cw = new CollisionWorld(snap);
        MovementProfile profile = profile(snap);
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(4.5, F, 0.5);
        // crosses in +z direction at x=2.5, away from the start position -> early WAIT edges are safe
        List<DynamicObstacle> moving = List.of(new ConstantVelocityObstacle(1,
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(2.5, F, 3.5)), new Vector3(0, 0, -0.2), 0, 600, 0.0));
        var planner = new CompactTemporalActionPlanner(new ActionMotionChecker(cw, profile, true), profile, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR, 12000, 60, 5, 0.2, true));
        var r = planner.plan(start, goal, 0, moving, 600);
        assertTrue(r.stats().waitTransitions() > 0, "moving obstacle keeps time-expanded WAIT edges");
    }
}
