package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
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

/** Phase-10: generator env effect, time model, motion state, validation. */
class TrajectoryTest {
    private static final AABB B = AABB.of(0, -2, 0, 30, 10, 30);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static MotionStateResolver grounded() {
        return (p, v, t) -> MotionState.GROUNDED;
    }
    private TrajectoryGenerator gen(VelocityProfile vp) {
        return new TrajectoryGenerator(vp, ContactPolicy.ALLOW_TOUCHING, grounded());
    }

    @Test void straightPathGeneratesValidTrajectory() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1, 0, 1), new Vector3(20, 0, 1)), prof(), 1);
        var r = gen(VelocityProfile.defaults()).generate(p, env);
        assertEquals("GENERATED", r.status(), r.reason());
        assertNotNull(r.trajectory());
        assertTrue(r.trajectory().duration() > 0);
    }

    @Test void envRevisionMismatchRejected() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(20,0,1)), prof(), 1);
        EnvironmentSnapshot other = new EnvironmentSnapshot(2, List.of(), B);
        var r = gen(VelocityProfile.defaults()).generate(p, other);
        assertEquals("INVALID", r.status());
        assertTrue(r.reason().contains("revision"));
    }

    @Test void envActuallyUsedForStaticValidation() {
        // wall blocks the straight path; generator must reject using THIS env, not ignore it
        EnvironmentSnapshot wall = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(1, new BoxShape(AABB.of(8,-1,0,9,6,10)), Transform3D.IDENTITY)), B);
        Path p = Path.of(List.of(new Vector3(1,0,5), new Vector3(20,0,5)), prof(), 1);
        var r = gen(VelocityProfile.defaults()).generate(p, wall);
        assertEquals("INVALID", r.status(), "wall must invalidate generated trajectory");
    }

    @Test void unsupportedResolverRejects() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(20,0,1)), prof(), 1);
        TrajectoryGenerator g = new TrajectoryGenerator(VelocityProfile.defaults(),
                ContactPolicy.ALLOW_TOUCHING, TrajectoryGenerator.unsupportedResolver());
        var r = g.generate(p, env);
        assertEquals("UNSUPPORTED", r.status(), "no motion model -> explicit UNSUPPORTED");
    }

    @Test void timeModelStartsAtRestAndEndsAtRest() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(0,0,0), new Vector3(20,0,0)), prof(), 1);
        var r = gen(VelocityProfile.defaults()).generate(p, env);
        assertEquals("GENERATED", r.status(), r.reason());
        var pts = r.trajectory().points();
        assertEquals(0.0, pts.get(0).time(), 1e-9, "first point at t=0");
        assertEquals(0.0, pts.get(0).velocity().length(), 1e-9, "start at rest");
        assertEquals(0.0, pts.get(pts.size()-1).velocity().length(), 1e-9, "end at rest (real decel)");
        // time strictly increasing
        for (int i = 1; i < pts.size(); i++) assertTrue(pts.get(i).time() > pts.get(i-1).time());
    }

    @Test void trajectoryDurationConsistent() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(0,0,0), new Vector3(10,0,0)), prof(), 1);
        var r = gen(VelocityProfile.defaults()).generate(p, env);
        assertEquals("GENERATED", r.status());
        var pts = r.trajectory().points();
        assertEquals(pts.get(pts.size()-1).time() - pts.get(0).time(), r.trajectory().duration(), 1e-9);
    }

    @Test void noTrajectoryValidatedAgainstWrongEnv() {
        // phase-9 bug: generate with s1, validate with s2 silently passed. Now generate uses env itself.
        EnvironmentSnapshot s1 = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(20,0,1)), prof(), 1);
        var r1 = gen(VelocityProfile.defaults()).generate(p, s1);
        assertEquals("GENERATED", r1.status());
        // a wall at generation time must change the result
        EnvironmentSnapshot s2 = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(2, new BoxShape(AABB.of(8,-1,0,9,6,10)), Transform3D.IDENTITY)), B);
        var r2 = gen(VelocityProfile.defaults()).generate(p, s2);
        assertEquals("INVALID", r2.status(), "same revision but different geometry must invalidate");
    }
}
