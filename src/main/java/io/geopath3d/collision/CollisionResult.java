package io.geopath3d.collision;

import io.geopath3d.math.Vector3;

import java.util.List;
import java.util.OptionalDouble;

/**
 * Result of a static collision query. signedDistance is present only when the geometry pair
 * can provide an accurate value; unsupported pairs return supported=false and never fake a distance.
 */
public final class CollisionResult {
    private final boolean supported;
    private final CollisionState state;
    private final List<Vector3> contactPoints;
    private final Vector3 normal;
    private final double penetrationDepth;
    private final Double signedDistance;
    private final String unsupportedReason;

    private CollisionResult(boolean supported, CollisionState state, List<Vector3> contactPoints, Vector3 normal,
                            double penetrationDepth, Double signedDistance, String unsupportedReason) {
        this.supported = supported;
        this.state = state;
        this.contactPoints = contactPoints;
        this.normal = normal;
        this.penetrationDepth = penetrationDepth;
        this.signedDistance = signedDistance;
        this.unsupportedReason = unsupportedReason;
    }

    public static CollisionResult unsupported(String reason) {
        return new CollisionResult(false, null, List.of(), null, Double.NaN, null, reason);
    }

    public static CollisionResult of(CollisionState state, List<Vector3> contacts, Vector3 normal,
                                     double penetrationDepth, Double signedDistance) {
        return new CollisionResult(true, state, List.copyOf(contacts), normal, penetrationDepth, signedDistance, null);
    }

    public boolean supported() { return supported; }
    public CollisionState state() { return state; }
    public List<Vector3> contactPoints() { return contactPoints; }
    public Vector3 normal() { return normal; }
    public double penetrationDepth() { return penetrationDepth; }
    public OptionalDouble signedDistance() {
        return signedDistance == null ? OptionalDouble.empty() : OptionalDouble.of(signedDistance);
    }
    public String unsupportedReason() { return unsupportedReason; }

    public boolean isColliding(ContactPolicy policy) {
        if (!supported) throw new IllegalStateException("Unsupported collision pair: " + unsupportedReason);
        return policy.isCollision(state);
    }
}
