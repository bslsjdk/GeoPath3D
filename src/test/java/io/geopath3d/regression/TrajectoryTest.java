package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.Vector3;
import io.geopath3d.math.Transform3D;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.trajectory.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-6: trajectory generation, turn limits, monotonic time, safety fallback. */
class TrajectoryTest {
    private static final AABB B = AABB.of(0, -2, 0, 30, 10, 30);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static PathValidator validator(EnvironmentSnapshot env) {
        return new PathValidator(new CollisionWorld(env), new io.geopath3d.collision.ContinuousCollisionDetector(),
                ContactPolicy.ALLOW_TOUCHING);
    }

    private TrajectoryGenerator gen(EnvironmentSnapshot env, VelocityProfile vp) {
        return new TrajectoryGenerator(vp, validator(env));
    }

    @Test void straightPathGeneratesValidTrajectory() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1, 0, 1), new Vector3(20, 0, 1)), prof(), 1);
        Trajectory t = gen(env, VelocityProfile.defaults()).generate(p, env);
        assertTrue(t.validated());
        assertEquals(2, t.size());
        assertTrue(t.duration() > 0);
        assertTrue(t.points().get(1).time() >= t.points().get(0).time());
    }

    @Test void timeIsMonotonicAndVelocityLimitRespected() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path p = Path.of(List.of(new Vector3(1, 0, 1), new Vector3(5, 0, 1), new Vector3(9, 0, 5)), prof(), 1);
        Trajectory t = gen(env, VelocityProfile.defaults()).generate(p, env);
        double prev = -1;
        for (TrajectoryPoint pt : t.points()) {
            assertTrue(pt.time() >= prev, "time must be monotonic");
            assertTrue(pt.velocity().length() <= VelocityProfile.defaults().maxSpeed() + 1e-9);
            prev = pt.time();
        }
    }

    @Test void sharpTurnReducesSpeed() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        // Near 180° turn: speed at first waypoint must be below max due to turn-rate limit.
        Path p = Path.of(List.of(new Vector3(5, 0, 5), new Vector3(10, 0, 5), new Vector3(5.2, 0, 5)), prof(), 1);
        Trajectory t = gen(env, new VelocityProfile(5.0, 8.0, 10.0, 0.5, 1.0)).generate(p, env);
        assertTrue(t.validated() || t.fallbackReason() != null);
        // At least one point must reflect turning slowdown (or a safe fallback).
        boolean slowed = t.points().stream().anyMatch(pt -> pt.velocity().length() < 5.0 - 1e-9);
        assertTrue(slowed || t.fallbackReason() != null, "sharp turn must slow down or safely fall back");
    }

    @Test void collisionPathFallsBackSafely() {
        // Path that crosses a wall: generator must NOT output it as a validated trajectory.
        EnvironmentSnapshot env = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(1, new BoxShape(AABB.of(8, -1, 0, 9, 6, 10)), Transform3D.IDENTITY)), B);
        Path p = Path.of(List.of(new Vector3(1, 0, 5), new Vector3(15, 0, 5)), prof(), 1);
        Trajectory t = gen(env, VelocityProfile.defaults()).generate(p, env);
        assertFalse(t.validated());
        assertNotNull(t.fallbackReason());
        // Fallback still covers the original waypoints (no invented geometry).
        assertEquals(2, t.size());
    }

    @Test void geometricLengthDiffersFromTrajectoryDuration() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        Path flat = Path.of(List.of(new Vector3(1, 0, 1), new Vector3(21, 0, 1)), prof(), 1);
        Path zig = Path.of(List.of(new Vector3(1, 0, 1), new Vector3(6, 0, 6),
                new Vector3(11, 0, 1), new Vector3(16, 0, 6), new Vector3(21, 0, 1)), prof(), 1);
        Trajectory tf = gen(env, new VelocityProfile(5.0, 8.0, 10.0, 0.5, 1.0)).generate(flat, env);
        Trajectory tz = gen(env, new VelocityProfile(5.0, 8.0, 10.0, 0.5, 1.0)).generate(zig, env);
        assertTrue(tz.duration() > tf.duration(), "zigzag trajectory should take longer than straight");
    }
}
