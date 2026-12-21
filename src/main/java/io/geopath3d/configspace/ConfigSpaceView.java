package io.geopath3d.configspace;

import io.geopath3d.collision.CollisionDetector;
import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.CollisionState;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * Configuration-space forbidden region for fixed-orientation translation of an agent shape A
 * against obstacle O. For axis-aligned boxes the Minkowski sum is exact:
 * C = [Omin - Amax, Omax - Amin] (agent local AABB, not necessarily centered).
 *
 * For non-box agents (sphere/compound with spheres) the view exposes an exact sphere-obstacle
 * test and a conservative AABB outer approximation flagged as such. A conservative approximation
 * must never claim free space that is actually forbidden.
 */
public final class ConfigSpaceView {
    private final Shape3D agentShape;
    private final Transform3D agentReferenceTransform; // orientation + local offset of the reference frame
    private final NumericTolerance tol;
    private final CollisionDetector detector;

    public ConfigSpaceView(Shape3D agentShape, Transform3D agentReferenceTransform, NumericTolerance tol) {
        if (agentShape == null || agentReferenceTransform == null) throw new IllegalArgumentException("agent shape and reference transform required");
        this.agentShape = agentShape;
        this.agentReferenceTransform = agentReferenceTransform;
        this.tol = tol;
        this.detector = new CollisionDetector(tol);
    }

    public ConfigSpaceView(Shape3D agentShape, NumericTolerance tol) {
        this(agentShape, Transform3D.IDENTITY, tol);
    }

    /** True when placing the agent's reference point at position (orientation fixed) collides with obstacle. */
    public boolean isForbidden(Shape3D obstacle, Transform3D obstacleTransform, Vector3 position, ContactPolicy policy) {
        CollisionResult r = detector.test(agentShape, agentReferenceTransform.withTranslation(position), obstacle, obstacleTransform, policy);
        if (!r.supported()) throw new IllegalStateException("Unsupported config-space pair: " + r.unsupportedReason());
        return policy.isCollision(r.state());
    }

    /** Exact forbidden AABB for a BoxShape agent and BoxShape obstacle (no rotation on obstacle). */
    public static AABB exactForbiddenAabb(AABB agentLocalBox, AABB obstacleWorldBox) {
        return new AABB(
                new Vector3(obstacleWorldBox.minX() - agentLocalBox.maxX(), obstacleWorldBox.minY() - agentLocalBox.maxY(), obstacleWorldBox.minZ() - agentLocalBox.maxZ()),
                new Vector3(obstacleWorldBox.maxX() - agentLocalBox.minX(), obstacleWorldBox.maxY() - agentLocalBox.minY(), obstacleWorldBox.maxZ() - agentLocalBox.minZ()));
    }

    /**
     * Exact forbidden point test for an axis-aligned BoxShape agent against an AABB obstacle:
     * the point lies in the Minkowski sum iff the agent box placed at that point intersects the obstacle.
     */
    public static boolean forbiddenContains(AABB agentLocalBox, AABB obstacleWorldBox, Vector3 point, ContactPolicy policy, NumericTolerance tol) {
        AABB agentAt = agentLocalBox.translate(point);
        CollisionResult r = new CollisionDetector(tol).boxBox(agentAt, obstacleWorldBox);
        return policy.isCollision(r.state());
    }

    /**
     * Conservative outer approximation for a Sphere agent: the AABB of the Minkowski sum is a box
     * with half extents (obstacle half extents + sphere radius). Marked conservative; may reject
     * some free positions (never accepts a forbidden one).
     */
    public static AABB conservativeSphereForbiddenAabb(AABB obstacleWorldBox, double radius) {
        Vector3 h = obstacleWorldBox.halfExtents();
        return new AABB(
                obstacleWorldBox.center().subtract(h.add(new Vector3(radius, radius, radius))),
                obstacleWorldBox.center().add(h.add(new Vector3(radius, radius, radius))));
    }

    public Shape3D agentShape() { return agentShape; }
    public Transform3D referenceTransform() { return agentReferenceTransform; }
    public NumericTolerance tolerance() { return tol; }

    /** Exactness classification for the view's current agent/obstacle combination. */
    public enum Approximation { EXACT, CONSERVATIVE_OUTER, UNSUPPORTED }

    public Approximation approximationFor(Shape3D obstacle) {
        if (isBoxLike(agentShape) && isBoxLike(obstacle)) return Approximation.EXACT;
        if (agentShape instanceof io.geopath3d.geometry.Sphere) return Approximation.CONSERVATIVE_OUTER;
        return Approximation.UNSUPPORTED;
    }

    private static boolean isBoxLike(Shape3D shape) {
        if (shape instanceof BoxShape) return true;
        if (shape instanceof CompoundShape c) {
            for (Shape3D s : c.children()) if (!isBoxLike(s)) return false;
            return true;
        }
        return false;
    }
}
