package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.path.Path;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-11: explicit segments, absolute time, window interpolation, clearance, broad phase. */
class KinematicConsistencyTest {
    private static final AABB B = AABB.of(0,-2,0,40,8,40);
    private static final MotionStateResolver GROUNDED = (p,v,t) -> MotionState.GROUNDED;

    private static TrajectorySegment accelSeg(double t0) {
        // p=0, v=2, a=4, duration 2 -> p(2)=0+4+8=12
        return TrajectorySegment.constantAcceleration(Vector3.ZERO, new Vector3(2,0,0), new Vector3(4,0,0), t0, 2);
    }

    @Test void segmentInterpolationMatchesQuadratic() {
        TrajectorySegment s = accelSeg(0);
        assertEquals(0, s.positionAt(0).x(), 1e-9);
        assertEquals(12, s.positionAt(2).x(), 1e-9); // 2*2 + 0.5*4*4 = 12
        assertEquals(10, s.velocityAt(2).x(), 1e-9); // 2 + 4*2 = 10
        TrajectorySegment[] parts = s.split(1);
        // at tau=1: p = 2*1 + 0.5*4*1 = 4 ; v = 2 + 4*1 = 6
        assertEquals(4, parts[0].p1().x(), 1e-9);
        assertEquals(6, parts[1].v0().x(), 1e-9);
    }

    @Test void splitIsContinuous() {
        TrajectorySegment[] parts = accelSeg(0).split(0.7);
        assertEquals(parts[0].p1().x(), parts[1].p0().x(), 1e-9);
        assertEquals(parts[0].v1().x(), parts[1].v0().x(), 1e-9);
        assertEquals(parts[0].t1(), parts[1].t0(), 1e-9);
        assertEquals(2.0, parts[0].dt() + parts[1].dt(), 1e-9);
    }

    @Test void nonzeroAbsoluteStartPreserved() {
        Trajectory t = Trajectory.ofSegments(List.of(accelSeg(100)), null, false, null);
        assertEquals(100, t.startTime(), 1e-9);
        assertEquals(2, t.duration(), 1e-9);
        assertEquals(102, t.endTime(), 1e-9);
    }

    @Test void windowCroppingUsesTrueInterpolation() {
        // obstacle placed so collision occurs only in the middle of the segment
        // segment p(t)=2t+2t² from t=0..2; at t=1 p=4, at t=1.5 p=7.5
        DynamicObstacle obs = new ConstantVelocityObstacle(1, new Sphere(0.3),
                Transform3D.translation(new Vector3(3.5,0,0)), Vector3.ZERO, 0, 10, 0);
        TrajectorySegment gentle = TrajectorySegment.constantAcceleration(Vector3.ZERO,
                new Vector3(1,0,0), new Vector3(1,0,0), 0, 2); // v1=3 <= vmax=5
        Trajectory t = Trajectory.ofSegments(List.of(gentle), null, false, null);
        TrajectoryValidator v = new TrajectoryValidator(VelocityProfile.defaults(), new Sphere(0.3), 0);
        // full window includes collision
        assertFalse(v.validate(t, List.of(obs), 0, 2).valid());
        // cropped window before collision -> should NOT count the collision
        assertTrue(v.validate(t, List.of(obs), 0, 1.0).valid(), "collision at t~1.5 outside [0,1]");
        // cropped window at exact node boundary
        assertTrue(v.validate(t, List.of(obs), 0, 1.0).valid());
    }

    @Test void clearanceMonotonicity() {
        DynamicObstacle obs = new ConstantVelocityObstacle(2, new Sphere(0.5),
                Transform3D.translation(new Vector3(4,0,0)), Vector3.ZERO, 0, 10, 0);
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(Vector3.ZERO, new Vector3(2,0,0), 0, 2)), null, false, null);
        TrajectoryValidator v0 = new TrajectoryValidator(VelocityProfile.defaults(), new Sphere(0.3), 0);
        TrajectoryValidator vBig = new TrajectoryValidator(VelocityProfile.defaults(), new Sphere(0.3), 2.0);
        boolean c0 = v0.validate(t, List.of(obs), 0, 2).valid();
        boolean cBig = vBig.validate(t, List.of(obs), 0, 2).valid();
        if (!c0) assertTrue(!cBig, "larger clearance must never turn collision into safe");
    }

    @Test void spatialBroadPhaseExcludesFarObstacle() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        DynamicObstacle near = new ConstantVelocityObstacle(3, new Sphere(0.5),
                Transform3D.translation(new Vector3(5,0,0)), Vector3.ZERO, 0, 10, 0);
        DynamicObstacle far = new ConstantVelocityObstacle(4, new Sphere(0.5),
                Transform3D.translation(new Vector3(35,0,0)), Vector3.ZERO, 0, 10, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(near, far), 1, 0, 10);
        AABB swept = new AABB(new Vector3(0,-1,-1), new Vector3(10,1,1));
        var cand = env.candidatesOver(swept, 0, 2);
        assertEquals(1, cand.size(), "far obstacle must be excluded by spatial broad phase");
        assertEquals(3, cand.get(0).id());
    }

    @Test void unreliableBoundsNeverExcluded() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        DynamicObstacle weird = new DynamicObstacle() {
            public long id() { return 5; }
            public Shape3D shape() { return new Sphere(1); }
            public Transform3D transformAt(double t) { return Transform3D.IDENTITY; }
            public AABB boundsOver(double a, double b) { throw new RuntimeException("unknown"); }
            public double validFrom() { return 0; }
            public double validTo() { return 10; }
            public double errorAt(double t) { return 0; }
        };
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(weird), 1, 0, 10);
        AABB swept = new AABB(new Vector3(0,-1,-1), new Vector3(10,1,1));
        assertEquals(1, env.candidatesOver(swept, 0, 2).size(), "unreliable bounds must be kept");
    }

    @Test void generatorMultiWaypointNoDuplicateTimestamps() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        io.geopath3d.movement.MovementProfile mp = io.geopath3d.movement.MovementProfile.builder("a",
                new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3))).maxHorizontalStep(1).build();
        Path p = Path.of(List.of(new Vector3(0,0,0), new Vector3(10,0,0), new Vector3(10,0,10)), mp, 1);
        var gen = new TrajectoryGenerator(VelocityProfile.defaults(), ContactPolicy.ALLOW_TOUCHING, GROUNDED)
                .generate(p, env, 50); // absolute start 50
        assertEquals("GENERATED", gen.status(), gen.reason());
        var segs = gen.trajectory().segments();
        for (int i = 1; i < segs.size(); i++) {
            assertTrue(segs.get(i).t0() > segs.get(i-1).t0(), "no duplicate timestamps");
        }
        assertEquals(50, gen.trajectory().startTime(), 1e-9);
    }

    @Test void unsupportedVelocityProfilePropagatesToValidator() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(), 1, 0, 20);
        io.geopath3d.movement.MovementProfile mp = io.geopath3d.movement.MovementProfile.builder("a",
                new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3))).maxHorizontalStep(1).build();
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(10,0,1)), mp, 1);
        VelocityProfile fast = new VelocityProfile(20, 30, 30, Math.PI, 0); // custom speed
        var vr = api.generateAndValidateTemporal(p, env, new Sphere(0.3), 0, fast, 0, GROUNDED);
        assertEquals("VALIDATED", vr.status(), vr.reason());
    }
}
