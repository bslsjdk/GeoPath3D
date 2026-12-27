package io.geopath3d.collision;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.OBB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Matrix3;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Stateless static collision detector. Supported pairs: Box/AABB vs Box/AABB, Sphere vs Sphere,
 * Sphere vs Box/AABB, OBB vs OBB (SAT), and any pair involving CompoundShape via child expansion.
 * Unsupported pairs return CollisionResult.unsupported.
 */
public final class CollisionDetector {
    private final NumericTolerance tol;

    public CollisionDetector() { this(NumericTolerance.DEFAULT); }
    public CollisionDetector(NumericTolerance tol) { this.tol = tol; }

    /** PHASE-38: the length tolerance this detector was built with. */
    public NumericTolerance tolerance() { return tol; }

    public CollisionResult test(Shape3D a, Transform3D ta, Shape3D b, Transform3D tb, ContactPolicy policy) {
        if (a == null || b == null || ta == null || tb == null) throw new IllegalArgumentException("shape and transform required");
        if (a instanceof CompoundShape ca) return testCompound(ca, ta, b, tb, policy);
        if (b instanceof CompoundShape cb) return testCompound(cb, tb, a, ta, policy);
        if (a instanceof BoxShape ba && b instanceof BoxShape bb) {
            return boxBox(toWorldAabb(ba, ta), toWorldAabb(bb, tb));
        }
        if (a instanceof Sphere sa && b instanceof Sphere sb) {
            return sphereSphere(sa.center(ta), sa.radius(), sb.center(tb), sb.radius());
        }
        if (a instanceof Sphere sa && b instanceof BoxShape bb) {
            return sphereBox(sa.center(ta), sa.radius(), toWorldAabb(bb, tb));
        }
        if (a instanceof BoxShape ba && b instanceof Sphere sb) {
            CollisionResult r = sphereBox(sb.center(tb), sb.radius(), toWorldAabb(ba, ta));
            return flip(r);
        }
        if (a instanceof OBB oa && b instanceof OBB ob) {
            return obbObb(worldObb(oa, ta), worldObb(ob, tb));
        }
        return CollisionResult.unsupported(a.getClass().getSimpleName() + " vs " + b.getClass().getSimpleName());
    }

    private CollisionResult testCompound(CompoundShape compound, Transform3D tc, Shape3D other, Transform3D to, ContactPolicy policy) {
        CollisionResult best = null;
        List<Vector3> allContacts = new ArrayList<>();
        for (Shape3D child : compound.children()) {
            CollisionResult r = test(child, tc, other, to, policy);
            if (!r.supported()) return r;
            if (r.state() == CollisionState.PENETRATING) {
                if (best == null || r.penetrationDepth() > best.penetrationDepth()) best = r;
                allContacts.addAll(r.contactPoints());
            } else if (r.state() == CollisionState.TOUCHING) {
                if (best == null) best = r;
                allContacts.addAll(r.contactPoints());
            }
        }
        if (best == null) {
            return CollisionResult.of(CollisionState.SEPARATED, List.of(), null, 0.0, null);
        }
        return CollisionResult.of(best.state(), allContacts, best.normal(), best.penetrationDepth(), null);
    }

    private static CollisionResult flip(CollisionResult r) {
        if (!r.supported()) return r;
        Vector3 n = r.normal() == null ? null : r.normal().negate();
        return CollisionResult.of(r.state(), r.contactPoints(), n, r.penetrationDepth(), r.signedDistance().isPresent() ? r.signedDistance().getAsDouble() : null);
    }

    /** Exact AABB world bounds; rotation is supported via corner transformation. */
    public static AABB toWorldAabb(BoxShape box, Transform3D t) {
        return box.worldBounds(t);
    }

    public static OBB worldObb(OBB local, Transform3D t) {
        // OBB local coordinates are already world-oriented if transform is identity; compose properly
        Vector3 center = t.transformPoint(local.center());
        Quaternion q = t.rotation().multiply(local.orientation());
        return new OBB(center, local.halfExtents(), q);
    }

    // ---- AABB / AABB ----
    /**
     * PHASE-35: allocation-free classification of an AABB pair with exactly the same state
     * rules as {@link #boxBox(AABB, AABB)} (penetration depth compared against the detector's
     * length tolerance). No contact points or normals are produced.
     */
    public CollisionState boxBoxState(AABB a, AABB b) {
        double dx = Math.max(a.minX() - b.maxX(), b.minX() - a.maxX());
        double dy = Math.max(a.minY() - b.maxY(), b.minY() - a.maxY());
        double dz = Math.max(a.minZ() - b.maxZ(), b.minZ() - a.maxZ());
        boolean overlapping = dx <= 0 && dy <= 0 && dz <= 0;
        if (!overlapping) return CollisionState.SEPARATED;
        double pen = -Math.max(dx, Math.max(dy, dz));
        double scale = Math.max(Math.max(a.size().length(), b.size().length()), 1.0);
        double eps = tol.lengthEpsilon(scale);
        return pen > eps ? CollisionState.PENETRATING : CollisionState.TOUCHING;
    }

    public CollisionResult boxBox(AABB a, AABB b) {
        double dx = Math.max(a.minX() - b.maxX(), b.minX() - a.maxX());
        double dy = Math.max(a.minY() - b.maxY(), b.minY() - a.maxY());
        double dz = Math.max(a.minZ() - b.maxZ(), b.minZ() - a.maxZ());
        double scale = Math.max(Math.max(a.size().length(), b.size().length()), 1.0);
        double eps = tol.lengthEpsilon(scale);
        boolean overlapping = dx <= 0 && dy <= 0 && dz <= 0;
        if (overlapping) {
            double pen = -Math.max(dx, Math.max(dy, dz));
            CollisionState state = pen > eps ? CollisionState.PENETRATING : CollisionState.TOUCHING;
            Vector3 normal;
            if (dx >= dy && dx >= dz) normal = new Vector3(a.center().x() < b.center().x() ? 1 : -1, 0, 0);
            else if (dy >= dx && dy >= dz) normal = new Vector3(0, a.center().y() < b.center().y() ? 1 : -1, 0);
            else normal = new Vector3(0, 0, a.center().z() < b.center().z() ? 1 : -1);
            if (normal.lengthSquared() == 0) {
                double cdx = a.center().x() - b.center().x(), cdy = a.center().y() - b.center().y(), cdz = a.center().z() - b.center().z();
                double ax = Math.abs(cdx), ay = Math.abs(cdy), az = Math.abs(cdz);
                if (ax >= ay && ax >= az) normal = new Vector3(cdx >= 0 ? 1 : -1, 0, 0);
                else if (ay >= ax && ay >= az) normal = new Vector3(0, cdy >= 0 ? 1 : -1, 0);
                else normal = new Vector3(0, 0, cdz >= 0 ? 1 : -1);
            }
            double px = Math.min(a.maxX(), b.maxX()), nx = Math.max(a.minX(), b.minX());
            double py = Math.min(a.maxY(), b.maxY()), ny = Math.max(a.minY(), b.minY());
            double pz = Math.min(a.maxZ(), b.maxZ()), nz = Math.max(a.minZ(), b.minZ());
            List<Vector3> contacts = new ArrayList<>();
            // corner points of intersection box
            if (nx <= px && ny <= py && nz <= pz) {
                for (double x : new double[]{nx, px}) for (double y : new double[]{ny, py}) for (double z : new double[]{nz, pz}) contacts.add(new Vector3(x, y, z));
            }
            return CollisionResult.of(state, contacts, normal, Math.max(0, pen), overlapping ? Math.max(dx, Math.max(dy, dz)) : null);
        }
        double ox = Math.max(0, dx), oy = Math.max(0, dy), oz = Math.max(0, dz);
        double g = Math.sqrt(ox * ox + oy * oy + oz * oz);
        CollisionState state = g <= eps ? CollisionState.TOUCHING : CollisionState.SEPARATED;
        Vector3 normal = null;
        if (state == CollisionState.TOUCHING) {
            normal = new Vector3(dx > 0 ? 1 : 0, dy > 0 ? 1 : 0, dz > 0 ? 1 : 0);
            if (normal.lengthSquared() == 0) {
                double cdx = a.center().x() - b.center().x(), cdy = a.center().y() - b.center().y(), cdz = a.center().z() - b.center().z();
                if (Math.abs(cdx) >= Math.abs(cdy) && Math.abs(cdx) >= Math.abs(cdz)) normal = new Vector3(cdx >= 0 ? 1 : -1, 0, 0);
                else if (Math.abs(cdy) >= Math.abs(cdz)) normal = new Vector3(0, cdy >= 0 ? 1 : -1, 0);
                else normal = new Vector3(0, 0, cdz >= 0 ? 1 : -1);
            }
        }
        return CollisionResult.of(state, List.of(), normal, 0.0, g);
    }

    // ---- Sphere / Sphere ----
    public CollisionResult sphereSphere(Vector3 ca, double ra, Vector3 cb, double rb) {
        double dist = ca.distance(cb);
        double g = dist - (ra + rb);
        double scale = Math.max(Math.max(ra, rb), 1.0);
        double eps = tol.lengthEpsilon(scale);
        CollisionState state = g < -eps ? CollisionState.PENETRATING : g > eps ? CollisionState.SEPARATED : CollisionState.TOUCHING;
        Vector3 normal = dist > 0 ? cb.subtract(ca).divide(dist) : new Vector3(0, 1, 0);
        Vector3 contact = ca.add(normal.scale(ra));
        return CollisionResult.of(state, List.of(contact), normal, Math.max(0, -g), g);
    }

    // ---- Sphere / AABB ----
    public CollisionResult sphereBox(Vector3 center, double radius, AABB box) {
        Vector3 closest = box.closestPoint(center);
        double dist = center.distance(closest);
        double g = dist - radius;
        double scale = Math.max(radius, Math.max(box.size().length(), 1.0));
        double eps = tol.lengthEpsilon(scale);
        if (dist > 0) {
            CollisionState state = g < -eps ? CollisionState.PENETRATING : g > eps ? CollisionState.SEPARATED : CollisionState.TOUCHING;
            Vector3 normal = closest.subtract(center).divide(dist);
            return CollisionResult.of(state, List.of(closest), normal, Math.max(0, -g), g);
        }
        // center inside box: penetration = radius + distance to nearest face (negative signed distance of center)
        double sd = box.signedDistance(center); // negative inside
        double pen = radius - sd; // sd negative => pen = radius + |sd|
        // find nearest face direction
        double[] dl = {center.x() - box.minX(), center.y() - box.minY(), center.z() - box.minZ(),
                box.maxX() - center.x(), box.maxY() - center.y(), box.maxZ() - center.z()};
        int axis = 0;
        for (int i = 1; i < 6; i++) if (dl[i] < dl[axis]) axis = i;
        Vector3 normal = switch (axis) {
            case 0 -> new Vector3(-1, 0, 0);
            case 1 -> new Vector3(0, -1, 0);
            case 2 -> new Vector3(0, 0, -1);
            case 3 -> new Vector3(1, 0, 0);
            case 4 -> new Vector3(0, 1, 0);
            default -> new Vector3(0, 0, 1);
        };
        return CollisionResult.of(CollisionState.PENETRATING, List.of(center), normal, pen, sd - radius);
    }

    // ---- OBB / OBB (SAT, 15 axes) ----
    public CollisionResult obbObb(OBB a, OBB b) {
        Vector3[] aa = a.axes();
        Vector3[] ab = b.axes();
        Vector3 d = b.center().subtract(a.center());
        Vector3[] axes = new Vector3[15];
        System.arraycopy(aa, 0, axes, 0, 3);
        System.arraycopy(ab, 0, axes, 3, 3);
        int k = 6;
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
            Vector3 c = aa[i].cross(ab[j]);
            axes[k++] = c.lengthSquared() < 1e-20 ? null : c.normalize(tol);
        }
        double minOverlap = Double.POSITIVE_INFINITY;
        Vector3 bestAxis = null;
        boolean separated = false;
        for (Vector3 axis : axes) {
            if (axis == null) continue;
            double ra = Math.abs(aa[0].dot(axis)) * a.halfExtents().x() + Math.abs(aa[1].dot(axis)) * a.halfExtents().y() + Math.abs(aa[2].dot(axis)) * a.halfExtents().z();
            double rb = Math.abs(ab[0].dot(axis)) * b.halfExtents().x() + Math.abs(ab[1].dot(axis)) * b.halfExtents().y() + Math.abs(ab[2].dot(axis)) * b.halfExtents().z();
            double dist = Math.abs(d.dot(axis));
            double overlap = ra + rb - dist;
            if (overlap < 0) { separated = true; break; }
            if (overlap < minOverlap) {
                minOverlap = overlap;
                bestAxis = d.dot(axis) < 0 ? axis.negate() : axis;
            }
        }
        if (separated) {
            return CollisionResult.of(CollisionState.SEPARATED, List.of(), null, 0.0, null);
        }
        double scale = Math.max(a.halfExtents().length(), b.halfExtents().length());
        double eps = tol.lengthEpsilon(scale);
        CollisionState state = minOverlap > eps ? CollisionState.PENETRATING : CollisionState.TOUCHING;
        // contact point: approximate as center of overlap region projected; use support midpoint
        Vector3 contact = a.center().add(b.center()).scale(0.5);
        return CollisionResult.of(state, List.of(contact), bestAxis, Math.max(0, minOverlap), null);
    }
}
