package io.geopath3d.movement;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.CollisionState;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Geometric ground-support model with explicit definitions.
 *
 * Definitions:
 *  - Footprint: the horizontal projection of the agent collision shape at a reference position.
 *  - Contact height: the lowest y of the agent collision shape at that position.
 *  - Support probe: a thin AABB directly below the footprint, extending down by probeDepth.
 *  - Supported: at least one environment object intersects the probe AND its top face is at or
 *    below the contact height (within tolerance). Suspended objects above the feet do NOT count.
 *
 * The probe width follows the agent's actual horizontal extents (no hardcoded 0.3), so changing
 * the agent size changes the passable region consistently.
 *
 * This model does NOT implement gravity/jumping; it answers "is this reference position supported".
 * Temporal support continuity along a segment is checked by {@link #supportAlong}.
 */
public final class SupportModel {
    private final CollisionWorld world;
    private final ContactPolicy policy;

    public SupportModel(CollisionWorld world) {
        this(world, world.defaultPolicy());
    }

    public SupportModel(CollisionWorld world, ContactPolicy policy) {
        if (world == null || policy == null) throw new IllegalArgumentException("arguments required");
        this.world = world; this.policy = policy;
    }

    /** Horizontal extents (min/max dx,dz) of the collision shape in the agent local frame. */
    private static AABB footprintLocal(Shape3D shape) {
        return shape.worldBounds(Transform3D.IDENTITY);
    }

    /** A reference position is supported if some object's top face lies within probeDepth below the feet. */
    public boolean isSupported(MovementProfile profile, Vector3 position) {
        if (!profile.requiresGroundSupport()) return true; // unconstrained movement needs no support
        AABB local = footprintLocal(profile.collisionShape());
        double footY = position.y() + local.minY();
        double probe = profile.groundSupportProbe();

        // probe spans the FULL footprint, from just below the feet downward by probe.
        AABB probeBox = new AABB(
                new Vector3(position.x() + local.minX(), footY - probe, position.z() + local.minZ()),
                new Vector3(position.x() + local.maxX(), footY - 1e-9, position.z() + local.maxZ()));

        for (CollisionObject o : world.queryAabb(probeBox)) {
            AABB ob = o.worldBounds();
            // The object's top face must be at or below the feet (within tolerance); objects
            // whose bottom is above the feet are overhead, not support.
            if (ob.maxY() <= footY + 1e-9 && ob.maxY() >= footY - probe - 1e-9) {
                return true;
            }
        }
        return false;
    }

    /** Checks support at every movement chunk along a segment. Returns the fraction of unsupported chunks,
     *  or -1 if the profile has no support requirement. */
    public double unsupportedFraction(MovementProfile profile, Vector3 from, Vector3 to) {
        if (!profile.requiresGroundSupport()) return -1;
        Vector3 delta = to.subtract(from);
        double horizontal = Math.hypot(delta.x(), delta.z());
        int n = 1;
        if (horizontal > profile.maxHorizontalStep()) n = Math.max(n, (int) Math.ceil(horizontal / profile.maxHorizontalStep()));
        double maxV = delta.y() >= 0 ? profile.maxUpStep() : profile.maxDownStep();
        if (maxV > 0 && Math.abs(delta.y()) > maxV) n = Math.max(n, (int) Math.ceil(Math.abs(delta.y()) / maxV));
        int unsupported = 0;
        for (int i = 0; i < n; i++) {
            Vector3 p = from.add(delta.scale((double) i / n));
            if (!isSupported(profile, p)) unsupported++;
        }
        return unsupported / (double) n;
    }

    /** True if the whole segment is continuously supported (every chunk). */
    public boolean supportAlong(MovementProfile profile, Vector3 from, Vector3 to) {
        double f = unsupportedFraction(profile, from, to);
        return f < 0 || f == 0;
    }
}
