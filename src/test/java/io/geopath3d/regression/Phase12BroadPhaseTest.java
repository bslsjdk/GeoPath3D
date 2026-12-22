package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-12: broad-phase leak (body size / clearance / curve extrema) + static curve. */
class Phase12BroadPhaseTest {
    private static final AABB B = AABB.of(0,-2,0,30,8,30);
    private static final MotionStateResolver GROUNDED = (p,v,t) -> MotionState.GROUNDED;
    private static final Shape3D BOX = new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3));

    /** Test A: agent reference point AABB misses obstacle, but body collides. */
    @Test void bodySizeBroadPhaseLeak() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        // obstacle sphere at y=1 (agent body height 0..1.8), x=3.
        // reference point moves along x at y=0; point AABB y=0 doesn't reach sphere y=1 r=0.6
        // but agent body (y up to 1.8) overlaps.
        DynamicObstacle obs = new ConstantVelocityObstacle(1, new Sphere(0.6),
                Transform3D.translation(new Vector3(3,1,0)), Vector3.ZERO, 0, 10, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(obs), 1, 0, 10);
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(new Vector3(0,0,0), new Vector3(2,0,0), 0, 3)), null, false, null);
        AABB swept = TemporalEnvironmentSnapshot.sweptBoundsOf(t, BOX, 0, 0, 3);
        assertNotNull(swept);
        assertTrue(swept.maxY() >= 1.0 - 0.6, "swept bounds must cover agent body height");
        // with effective shape the broad phase candidate must include the obstacle
        assertTrue(env.candidatesOver(swept, 0, 3).stream().anyMatch(o -> o.id() == 1),
                "obstacle at body height must be a broad-phase candidate");
    }

    /** Test B: clearance causes candidate leak - raw geometry clear, inflated collides. */
    @Test void clearanceBroadPhaseLeak() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        DynamicObstacle obs = new ConstantVelocityObstacle(2, new Sphere(0.5),
                Transform3D.translation(new Vector3(4,0,0)), Vector3.ZERO, 0, 10, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(obs), 1, 0, 10);
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(new Vector3(0,0,0), new Vector3(1,0,0), 0, 2)), null, false, null);
        // reference point reaches x=2, obstacle at x=4, gap 2 -> no raw collision;
        // with clearance 2.0 the effective sphere expands to reach x=4 -> candidate must appear
        AABB swept = TemporalEnvironmentSnapshot.sweptBoundsOf(t, new Sphere(0.3), 2.0, 0, 2);
        assertTrue(env.candidatesOver(swept, 0, 2).stream().anyMatch(o -> o.id() == 2),
                "clearance-expanded geometry must keep obstacle as candidate");
    }

    /** Test C: acceleration interior extremum - endpoints outside obstacle, interior enters. */
    @Test void accelerationInteriorExtremum() {
        // p(t) = (0, 4t - 2t^2, 0) over [0,2]: y peaks at t=1, y=2; endpoints y=0.
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantAcceleration(Vector3.ZERO, new Vector3(0,4,0), new Vector3(0,-4,0), 0, 2)),
                null, false, null);
        AABB swept = TemporalEnvironmentSnapshot.sweptBoundsOf(t, new Sphere(0.1), 0, 0, 2);
        assertNotNull(swept);
        assertTrue(swept.maxY() >= 2.0 - 1e-6, "interior extremum y=2 must be covered, got " + swept.maxY());
        // obstacle at y=2 must be a candidate even though both endpoints are y=0
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        DynamicObstacle obs = new ConstantVelocityObstacle(3, new Sphere(0.2),
                Transform3D.translation(new Vector3(0,2,0)), Vector3.ZERO, 0, 10, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(obs), 1, 0, 10);
        assertTrue(env.candidatesOver(swept, 0, 2).stream().anyMatch(o -> o.id() == 3),
                "interior-extremum obstacle must be a candidate");
    }

    /** Static curve: p0=(-1,1,0), v0=(2,0,0), a=(0,-4,0), T=1; small obstacle on interior curve. */
    @Test void staticCurveInteriorCollisionDetected() {
        // curve: x=-1+2t, y=1-2t^2. At t=0.5: (0, 0.5). Endpoint line from (-1,1) to (1,-3)
        // passes (0,-1) at t=0.5 -- far from (0,0.5). So obstacle at interior curve point is missed
        // by endpoint-line but caught by real-curve CCD.
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantAcceleration(new Vector3(-1,1,0), new Vector3(2,0,0),
                        new Vector3(0,-4,0), 0, 1)), null, false, null);
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(
                new CollisionObject(10, new Sphere(0.1),
                        Transform3D.translation(new Vector3(0,0.5,0)))), B);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(), 1, 0, 3);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        var r = api.validateTemporal(t, env, new Sphere(0.1), 0, VelocityProfile.defaults(), 0, 1);
        assertEquals("INVALID", r.status(), "real curve must catch interior static collision: " + r.reason());
    }
}
