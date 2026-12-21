package io.geopath3d.environment;

import io.geopath3d.collision.CollisionDetector;
import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Read-only view over an immutable EnvironmentSnapshot. Broad phase only filters candidates;
 * testCollision runs narrow phase against every candidate.
 */
public final class CollisionWorld {
    private final EnvironmentSnapshot snapshot;
    private final CollisionDetector detector;
    private final ContactPolicy defaultPolicy;

    public CollisionWorld(EnvironmentSnapshot snapshot, CollisionDetector detector, ContactPolicy defaultPolicy) {
        if (snapshot == null || detector == null || defaultPolicy == null) throw new IllegalArgumentException("arguments required");
        this.snapshot = snapshot;
        this.detector = detector;
        this.defaultPolicy = defaultPolicy;
    }

    public CollisionWorld(EnvironmentSnapshot snapshot) {
        this(snapshot, new CollisionDetector(), ContactPolicy.ALLOW_TOUCHING);
    }

    public EnvironmentSnapshot snapshot() { return snapshot; }
    public CollisionDetector detector() { return detector; }
    public ContactPolicy defaultPolicy() { return defaultPolicy; }

    public List<CollisionObject> queryAabb(AABB bounds) {
        if (bounds == null) throw new IllegalArgumentException("bounds required");
        List<CollisionObject> out = new ArrayList<>();
        for (Long id : snapshot.spatialIndex().query(bounds)) {
            CollisionObject o = snapshot.object(id);
            if (o != null && o.worldBounds().intersects(bounds)) out.add(o);
        }
        return out;
    }

    public CollisionResult testCollision(Shape3D shape, Transform3D transform) {
        return testCollision(shape, transform, defaultPolicy);
    }

    public CollisionResult testCollision(Shape3D shape, Transform3D transform, ContactPolicy policy) {
        if (shape == null || transform == null || policy == null) throw new IllegalArgumentException("arguments required");
        AABB bounds = shape.worldBounds(transform);
        CollisionResult best = null;
        List<io.geopath3d.math.Vector3> contacts = new ArrayList<>();
        for (CollisionObject o : queryAabb(bounds)) {
            CollisionResult r = detector.test(shape, transform, o.shape(), o.transform(), policy);
            if (!r.supported()) return r;
            if (r.state() == io.geopath3d.collision.CollisionState.PENETRATING) {
                if (best == null || r.penetrationDepth() > best.penetrationDepth()) best = r;
                contacts.addAll(r.contactPoints());
            } else if (r.state() == io.geopath3d.collision.CollisionState.TOUCHING && best == null) {
                best = r;
                contacts.addAll(r.contactPoints());
            }
        }
        if (best == null) return CollisionResult.of(io.geopath3d.collision.CollisionState.SEPARATED, List.of(), null, 0.0, null);
        return CollisionResult.of(best.state(), contacts, best.normal(), best.penetrationDepth(), null);
    }

    public boolean isColliding(Shape3D shape, Transform3D transform) {
        return testCollision(shape, transform, defaultPolicy).isColliding(defaultPolicy);
    }
}
