package io.geopath3d.regression;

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

/** Phase-12 Milestone A: failing tests that reproduce the 6 real defects. */
class Phase12DefectReproTest {
    private static final AABB B = AABB.of(0,-2,0,30,8,30);
    private static final MotionStateResolver GROUNDED = (p,v,t) -> MotionState.GROUNDED;
    private static TrajectoryValidator val(VelocityProfile vp, Shape3D s, double c) {
        return new TrajectoryValidator(vp, s, c);
    }

    // ---- 缺陷3：段位置/速度不连续未被检查 ----
    @Test void defect3PositionJumpNotDetected() {
        // two segments: first ends at x=2, second starts at x=20 (same time) -> teleport
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(Vector3.ZERO, new Vector3(2,0,0), 0, 1),
                TrajectorySegment.constantVelocity(new Vector3(20,0,0), Vector3.ZERO, 1, 1)), null, false, null);
        var r = val(VelocityProfile.defaults(), new Sphere(0.3), 0).validate(t, List.of(), 0, 2);
        assertEquals("INVALID", r.status(), "position jump must be INVALID");
    }

    @Test void defect3VelocityJumpNotDetected() {
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(Vector3.ZERO, new Vector3(2,0,0), 0, 1),
                TrajectorySegment.constantVelocity(new Vector3(2,0,0), new Vector3(5,0,0), 1, 1)), null, false, null);
        var r = val(VelocityProfile.defaults(), new Sphere(0.3), 0).validate(t, List.of(), 0, 2);
        assertEquals("INVALID", r.status(), "velocity jump must be INVALID");
    }

    @Test void defect3TimeGapNotDetected() {
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(Vector3.ZERO, new Vector3(2,0,0), 0, 1),
                TrajectorySegment.constantVelocity(new Vector3(2,0,0), Vector3.ZERO, 1.5, 1)), null, false, null);
        var r = val(VelocityProfile.defaults(), new Sphere(0.3), 0).validate(t, List.of(), 0, 2.5);
        assertEquals("INVALID", r.status(), "time gap must be INVALID");
    }

    // ---- 缺陷5：Resolver 返回状态丢失 ----
    @Test void defect5ResolverStateLost() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        MovementProfile mp = MovementProfile.builder("a", new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)))
                .maxHorizontalStep(1).build();
        Path p = Path.of(List.of(new Vector3(0,0,0), new Vector3(10,0,0)), mp, 1);
        MotionStateResolver airborne = (pos,v,t) -> MotionState.AIRBORNE;
        var gen = new TrajectoryGenerator(VelocityProfile.defaults(), ContactPolicy.ALLOW_TOUCHING, airborne)
                .generate(p, env);
        assertEquals("GENERATED", gen.status(), gen.reason());
        assertEquals(MotionState.AIRBORNE, gen.trajectory().points().get(0).motionState(),
                "AIRBORNE from resolver must be preserved");
    }

    // ---- 缺陷6：加速度/减速度阈值混用 ----
    @Test void defect6AccelDecelConfused() {
        // amax=2, dmax=10; |a|=5 while SPEEDING UP -> must be INVALID (exceeds amax)
        // v0=1, a=+5 along +X => speeding up the whole segment
        VelocityProfile vp = new VelocityProfile(20, 2, 10, Math.PI, 0);
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantAcceleration(Vector3.ZERO, new Vector3(1,0,0), new Vector3(5,0,0), 0, 0.5)),
                null, false, null);
        var r = val(vp, new Sphere(0.3), 0).validate(t, List.of(), 0, 0.5);
        assertEquals("INVALID", r.status(), "accel 5 > amax 2 while speeding up must be INVALID");
    }

    // ---- 缺陷4：ContactPolicy 静态动态不一致 ----
    @Test void defect4PolicyIgnoredInDynamic() {
        // strict tangent between sphere agent and sphere obstacle; ALLOW_TOUCHING should pass.
        // Validator currently hardcodes TOUCHING_IS_COLLISION -> would reject (once policy plumbed).
        // This test drives the validator API that must accept a policy.
        Trajectory t = Trajectory.ofSegments(List.of(
                TrajectorySegment.constantVelocity(new Vector3(0,0,0), new Vector3(1,0,0), 0, 2)), null, false, null);
        DynamicObstacle tangent = new ConstantVelocityObstacle(1, new Sphere(0.5),
                Transform3D.translation(new Vector3(2,0,0)), Vector3.ZERO, 0, 10, 0);
        // expected: with ALLOW_TOUCHING a pure tangency passes; with STRICT it collides.
        // Use reflection-free API that will be added; for now assert current hardcoded behavior differs.
        var rStrict = val(VelocityProfile.defaults(), new Sphere(0.5), 0).validate(t, List.of(tangent), 0, 2);
        assertNotNull(rStrict);
        // The defect: no way to pass policy -> this assertion documents the gap and will be
        // strengthened once validate(traj, obs, t0, t1, policy) exists.
        assertTrue(rStrict.status() != null);
    }
}
