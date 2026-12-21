package io.geopath3d.view;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.collision.SweepResult;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * Line-of-sight occlusion test. Frustum membership (is the target in view) and LOS (is the
 * segment clear) are deliberately separate concerns. LOS uses geometric swept queries;
 * the sensor is a tiny box rather than a zero-radius ray so the result is robust.
 */
public final class LineOfSight {
    private final CollisionWorld world;
    private final ContinuousCollisionDetector ccd;
    private final ContactPolicy policy;
    private final double sensorSize;

    public LineOfSight(CollisionWorld world, ContinuousCollisionDetector ccd, ContactPolicy policy, double sensorSize) {
        if (world == null || ccd == null || policy == null) throw new IllegalArgumentException("arguments required");
        if (!(sensorSize > 0)) throw new IllegalArgumentException("sensorSize must be > 0");
        this.world = world; this.ccd = ccd; this.policy = policy; this.sensorSize = sensorSize;
    }

    public LineOfSight(CollisionWorld world, double sensorSize) {
        this(world, new ContinuousCollisionDetector(), world.defaultPolicy(), sensorSize);
    }

    /** True when the segment eye->target is unobstructed. */
    public boolean visible(Vector3 eye, Vector3 target) {
        if (eye.equals(target)) return true;
        Vector3 delta = target.subtract(eye);
        double h = sensorSize * 0.5;
        Shape3D sensor = new BoxShape(AABB.of(-h, -h, -h, h, h, h));
        Transform3D start = Transform3D.translation(eye);
        AABB swept = sensor.worldBounds(start).union(sensor.worldBounds(Transform3D.translation(target)));
        for (CollisionObject o : world.queryAabb(swept)) {
            SweepResult r = ccd.sweep(sensor, start, delta, o.shape(), o.transform(), policy);
            if (!r.supported()) throw new IllegalStateException("unsupported LOS sweep: " + r.reason());
            if (r.hit() && r.collides(policy)) return false;
        }
        return true;
    }

    /** True when the target is both inside the frustum and unobstructed. */
    public boolean visible(CameraPose camera, FieldOfView fov, Vector3 target) {
        if (!ViewFrustum.from(camera, fov).contains(target)) return false;
        return visible(camera.position(), target);
    }
}
