package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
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

/** Phase-10: end-to-end main-chain integration of temporal validation. */
class TemporalIntegrationTest {
    private static final AABB B = AABB.of(0,-2,0,30,8,30);
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)))
                .maxHorizontalStep(1).build();
    }
    private static final MotionStateResolver grounded = (p,v,t) -> MotionState.GROUNDED;

    @Test void generateThenValidateTemporalThroughOfficialApi() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        // one dynamic obstacle far away (no collision)
        DynamicObstacle obs = new ConstantVelocityObstacle(10, new Sphere(0.5),
                Transform3D.translation(new Vector3(25,0,25)), new Vector3(0,0,0), 0, 20, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(obs), 1, 0, 20);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(20,0,1)), prof(), 1);
        var gen = api.generateTemporal(p, env, VelocityProfile.defaults(), grounded);
        assertEquals("GENERATED", gen.status(), gen.reason());
        var vr = api.validateTemporal(gen.trajectory(), env, new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)), 0, VelocityProfile.defaults(), 0, gen.trajectory().duration());
        assertEquals("VALIDATED", vr.status(), vr.reason());
    }

    @Test void dynamicCollisionDetectedThroughOfficialApi() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        // obstacle moves across the path x=1..20 at x=10
        DynamicObstacle obs = new ConstantVelocityObstacle(11, new Sphere(1.0),
                Transform3D.translation(new Vector3(10,0,5)), new Vector3(0,0,-2), 0, 20, 0);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(obs), 1, 0, 20);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(20,0,1)), prof(), 1);
        var gen = api.generateTemporal(p, env, VelocityProfile.defaults(), grounded);
        assertEquals("GENERATED", gen.status(), gen.reason());
        var vr = api.validateTemporal(gen.trajectory(), env, new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)), 0, VelocityProfile.defaults(), 0, gen.trajectory().duration());
        assertEquals("INVALID", vr.status(), "crossing obstacle must be caught by official API");
        assertTrue(vr.reason().contains("dynamic"), vr.reason());
    }

    @Test void windowOutsidePredictionIsUnsupported() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, List.of(), 1, 0, 5);
        Path p = Path.of(List.of(new Vector3(1,0,1), new Vector3(5,0,1)), prof(), 1);
        var gen = api.generateTemporal(p, env, VelocityProfile.defaults(), grounded);
        assertEquals("GENERATED", gen.status());
        var vr = api.validateTemporal(gen.trajectory(), env, new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)), 0, VelocityProfile.defaults(), 0, 10);
        assertEquals("UNSUPPORTED", vr.status(), "query beyond prediction window must be UNSUPPORTED");
    }

    @Test void staticAndDynamicIdsCannotConflict() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(5, new BoxShape(AABB.of(1,0,1,2,2,2)), Transform3D.IDENTITY)), B);
        DynamicObstacle dup = new ConstantVelocityObstacle(5, new Sphere(1), Transform3D.IDENTITY, Vector3.ZERO, 0, 5, 0);
        assertThrows(IllegalArgumentException.class,
                () -> new TemporalEnvironmentSnapshot(stat, List.of(dup), 1, 0, 5));
    }

    @Test void immutableDynamicList() {
        EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
        var mutable = new java.util.ArrayList<DynamicObstacle>();
        TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, mutable, 1, 0, 5);
        mutable.add(new ConstantVelocityObstacle(9, new Sphere(1), Transform3D.IDENTITY, Vector3.ZERO, 0, 5, 0));
        assertTrue(env.dynamicObstacles().isEmpty(), "snapshot must defensively copy dynamic list");
    }
}
