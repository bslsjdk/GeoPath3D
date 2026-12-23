package io.geopath3d.regression;

import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;

import java.util.ArrayList;
import java.util.List;

/** Shared fixture for PHASE-21 action tests: a flat floor plus arbitrary box obstacles. */
final class Phase21Fixture {
    static final double FLOOR_TOP = 64.0;
    static final double HALF_WIDTH = 0.3;
    static final double HEIGHT = 1.8;

    static final class Env {
        final List<CollisionObject> objects = new ArrayList<>();
        long nextId = 1;

        Env floor() {
            box(-8, FLOOR_TOP - 1, -8, 8, FLOOR_TOP, 8);
            return this;
        }

        Env box(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            objects.add(new CollisionObject(nextId++, new BoxShape(AABB.of(minX, minY, minZ, maxX, maxY, maxZ)),
                    Transform3D.IDENTITY));
            return this;
        }

        Env shape(Shape3D shape) {
            objects.add(new CollisionObject(nextId++, shape, Transform3D.IDENTITY));
            return this;
        }

        CollisionWorld world() {
            AABB bounds = AABB.of(-32, -16, -32, 32, 128, 32);
            return new CollisionWorld(new EnvironmentSnapshot(1, objects, bounds));
        }
    }

    static MovementProfile profile(MotionParameters motion) {
        return MovementProfile.builder("mc_player", new BoxShape(AABB.of(-HALF_WIDTH, 0, -HALF_WIDTH,
                        HALF_WIDTH, HEIGHT, HALF_WIDTH)))
                .maxHorizontalStep(0.5).maxUpStep(0.6).maxDownStep(3.0)
                .requiresGroundSupport(true).groundSupportProbe(0.05)
                .motion(motion)
                .build();
    }

    static MovementProfile profile() { return profile(MotionParameters.minecraftDefaults()); }

    static JumpDynamics.State stand(double x, double z) {
        return JumpDynamics.State.grounded(new Vector3(x, FLOOR_TOP, z));
    }

    static CollisionWorld world(Env env) { return env.world(); }

    static final ContactPolicy POLICY = ContactPolicy.ALLOW_TOUCHING;
}
