package io.geopath3d.collision;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.OBB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Continuous collision detection for fixed-orientation translation.
 * Box/AABB uses exact swept-SAT (slab) intervals; OBB uses swept SAT over 15 axes;
 * Sphere pairs are analytic; Sphere/Box uses exact conservative advancement with
 * a distance bound (no sparse sampling). Rotating motion is not supported and returns
 * an explicit unsupported result.
 */
public final class ContinuousCollisionDetector {
    private final NumericTolerance tol;
    private final CollisionDetector staticDetector;

    public ContinuousCollisionDetector() { this(NumericTolerance.DEFAULT); }
    public ContinuousCollisionDetector(NumericTolerance tol) {
        this.tol = tol;
        this.staticDetector = new CollisionDetector(tol);
    }

    public SweepResult sweep(Shape3D moving, Transform3D start, Vector3 translation, Shape3D obstacle,
                             Transform3D obstacleTransform, ContactPolicy policy) {
        if (moving == null || start == null || translation == null || obstacle == null || obstacleTransform == null) {
            throw new IllegalArgumentException("sweep arguments required");
        }
        if (!Double.isFinite(translation.x()) || !Double.isFinite(translation.y()) || !Double.isFinite(translation.z())) {
            throw new IllegalArgumentException("translation must be finite");
        }
        // Phase-4: rotation-aware CCD. The fixed-orientation sweep below handles translation only.
        // AABB-based branches (BoxShape/Sphere) would silently treat a rotated transform as its
        // enclosing AABB, which can hide a missed contact. Reject such cases explicitly instead
        // of pretending they are safe. OBB/OBB has a real swept-SAT branch and is allowed.
        if (!start.rotation().approxEquals(Quaternion.IDENTITY, tol)
                || !obstacleTransform.rotation().approxEquals(Quaternion.IDENTITY, tol)) {
            // Phase-5: even OBB/OBB is NOT a true rotating sweep - sweepObbObb uses the start
            // orientation axes throughout (no slerp). A rotating OBB request was proven to return
            // "safe" on genuinely penetrating cases (phase-5 S7). Reject ALL non-identity rotation
            // until a real rotating sweep exists; never return unverified rotation as safe.
            return SweepResult.unsupported("rotated sweep not supported for "
                    + moving.getClass().getSimpleName() + " vs " + obstacle.getClass().getSimpleName()
                    + " (translation-only sweep; rotating OBB is not a true rotating sweep)");
        }
        if (moving instanceof CompoundShape cm) return sweepCompound(cm, start, translation, obstacle, obstacleTransform, policy);
        if (obstacle instanceof CompoundShape co) {
            return sweepAgainstCompound(obstacleTransform, translation, moving, start, co, policy);
        }
        if (moving instanceof BoxShape mb && obstacle instanceof BoxShape ob) {
            return sweepAabb(aabbOf(mb, start), translation, aabbOf(ob, obstacleTransform), policy);
        }
        if (moving instanceof Sphere ms && obstacle instanceof Sphere os) {
            return sweepSphereSphere(ms.center(start), ms.radius(), translation, os.center(obstacleTransform), os.radius(), policy);
        }
        if (moving instanceof Sphere ms && obstacle instanceof BoxShape ob) {
            return sweepSphereBox(ms.center(start), ms.radius(), translation, aabbOf(ob, obstacleTransform));
        }
        if (moving instanceof BoxShape mb && obstacle instanceof Sphere os) {
            // Swap roles: equivalent to sweeping obstacle sphere backwards against static moving box.
            SweepResult r = sweepSphereBox(os.center(obstacleTransform), os.radius(), translation.negate(), aabbOf(mb, start));
            return flip(r);
        }
        if (moving instanceof OBB mo && obstacle instanceof OBB oo) {
            OBB wa = CollisionDetector.worldObb(mo, start);
            OBB wb = CollisionDetector.worldObb(oo, obstacleTransform);
            return sweepObbObb(wa, translation, wb);
        }
        return SweepResult.unsupported(moving.getClass().getSimpleName() + " vs " + obstacle.getClass().getSimpleName());
    }

    private SweepResult sweepAgainstCompound(Transform3D obstacleTransform, Vector3 translation, Shape3D moving,
                                             Transform3D start, CompoundShape compound, ContactPolicy policy) {
        // Sweep moving shape against every child of the compound; earliest event wins.
        SweepResult best = null;
        for (Shape3D child : compound.children()) {
            SweepResult r = sweep(moving, start, translation, child, obstacleTransform, policy);
            if (!r.supported()) return r;
            if (!r.hit()) continue;
            if (best == null || r.tContact() < best.tContact()) best = r;
        }
        return best == null ? SweepResult.noHit() : best;
    }

    private SweepResult sweepCompound(CompoundShape compound, Transform3D start, Vector3 translation,
                                      Shape3D obstacle, Transform3D obstacleTransform, ContactPolicy policy) {
        SweepResult best = null;
        for (Shape3D child : compound.children()) {
            SweepResult r = sweep(child, start, translation, obstacle, obstacleTransform, policy);
            if (!r.supported()) return r;
            if (!r.hit()) continue;
            if (best == null || r.tContact() < best.tContact()) best = r;
        }
        return best == null ? SweepResult.noHit() : best;
    }

    private static SweepResult flip(SweepResult r) {
        if (!r.supported() || !r.hit()) return r;
        Vector3 n = r.normal() == null ? null : r.normal().negate();
        return new SweepResult(true, true, r.initialOverlap(), r.tContact(), r.tPenetration(), n, null);
    }

    private static AABB aabbOf(BoxShape box, Transform3D t) { return box.worldBounds(t); }

    // ---- AABB swept SAT (slab) ----
    public SweepResult sweepAabb(AABB a, Vector3 translation, AABB b, ContactPolicy policy) {
        double[] amin = {a.minX(), a.minY(), a.minZ()};
        double[] amax = {a.maxX(), a.maxY(), a.maxZ()};
        double[] bmin = {b.minX(), b.minY(), b.minZ()};
        double[] bmax = {b.maxX(), b.maxY(), b.maxZ()};
        double[] d = {translation.x(), translation.y(), translation.z()};
        double tEnter = 0.0, tExit = 1.0;
        int enterAxis = -1;
        double enterSign = 0.0;
        for (int i = 0; i < 3; i++) {
            if (Math.abs(d[i]) < 1e-300) {
                if (amax[i] < bmin[i] || amin[i] > bmax[i]) return SweepResult.noHit();
                continue;
            }
            double t1 = (bmin[i] - amax[i]) / d[i];
            double t2 = (bmax[i] - amin[i]) / d[i];
            double sign = -1.0;
            if (t1 > t2) { double tmp = t1; t1 = t2; t2 = tmp; sign = 1.0; }
            // t1 is entry along axis i; normal opposes motion: if d>0 and entering from bmin side, normal = -axis
            if (t1 > tEnter) { tEnter = t1; enterAxis = i; enterSign = d[i] > 0 ? -1.0 : 1.0; }
            tExit = Math.min(tExit, t2);
            if (tEnter > tExit) return SweepResult.noHit();
        }
        double scale = Math.max(a.size().length(), b.size().length());
        double eps = tol.lengthEpsilon(scale);
        double speed = translation.length();
        if (speed == 0.0) {
            CollisionResult r = staticDetector.boxBox(a, b);
            if (r.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(r.normal());
            if (r.state() == CollisionState.TOUCHING) {
                if (policy == ContactPolicy.TOUCHING_IS_COLLISION) return SweepResult.initialOverlap(r.normal());
                return SweepResult.hit(0.0, Double.NaN, r.normal());
            }
            return SweepResult.noHit();
        }
        if (tExit < 0.0 || tEnter > 1.0) return SweepResult.noHit();
        if (tEnter < 0.0) tEnter = 0.0;
        if (tEnter > 1.0) return SweepResult.noHit();
        // initial state: if already overlapping at t=0 with depth > eps, report initial overlap
        CollisionResult at0 = staticDetector.boxBox(a, b);
        if (at0.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(at0.normal());
        Vector3 normal = enterAxis < 0 ? new Vector3(0, 0, 0) : switch (enterAxis) {
            case 0 -> new Vector3(enterSign, 0, 0);
            case 1 -> new Vector3(0, enterSign, 0);
            default -> new Vector3(0, 0, enterSign);
        };
        double tContact = tEnter;
        // penetration threshold: move beyond contact by eps/speed
        double tPen = tContact + (speed > 0 ? eps / speed : Double.POSITIVE_INFINITY);
        if (tPen > 1.0) tPen = Double.NaN;
        // If the contact is only a grazing touch (tContact == tExit within tolerance) and no penetration inside [0,1]
        if (tExit - tContact <= eps / speed && tExit < 1.0 && at0.state() == CollisionState.SEPARATED) {
            // grazing: still hit (contact) but no penetration
            tPen = Double.NaN;
        }
        if (policy == ContactPolicy.TOUCHING_IS_COLLISION) return SweepResult.hit(tContact, tContact, normal);
        if (Double.isNaN(tPen)) return SweepResult.hit(tContact, Double.NaN, normal);
        return SweepResult.hit(tContact, tPen, normal);
    }

    // ---- Sphere / Sphere ----
    public SweepResult sweepSphereSphere(Vector3 ca, double ra, Vector3 translation, Vector3 cb, double rb, ContactPolicy policy) {
        double eps = tol.lengthEpsilon(Math.max(ra, rb));
        Vector3 rel = ca.subtract(cb);
        double R = ra + rb;
        double a = translation.lengthSquared();
        double b = 2 * rel.dot(translation);
        double c = rel.lengthSquared() - R * R;
        if (a < 1e-300) {
            CollisionResult r = staticDetector.sphereSphere(ca, ra, cb, rb);
            if (r.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(r.normal());
            if (r.state() == CollisionState.TOUCHING) return SweepResult.hit(0.0, Double.NaN, r.normal());
            return SweepResult.noHit();
        }
        double disc = b * b - 4 * a * c;
        if (disc < 0) return SweepResult.noHit();
        double sq = Math.sqrt(disc);
        double t1 = (-b - sq) / (2 * a);
        double t2 = (-b + sq) / (2 * a);
        if (c < 0) return SweepResult.initialOverlap(rel.length() > 0 ? rel.normalize(tol) : new Vector3(0, 1, 0));
        if (t2 < 0 || t1 > 1) return SweepResult.noHit();
        double tContact = Math.max(0.0, t1);
        if (tContact > 1.0) return SweepResult.noHit();
        Vector3 p = ca.add(translation.scale(tContact));
        Vector3 n = p.subtract(cb);
        n = n.length() > 0 ? n.normalize(tol) : new Vector3(0, 1, 0);
        // Tangency (disc ~ 0) means the spheres just touch, never penetrate: tPenetration must
        // stay NaN so ALLOW_TOUCHING treats it as a legal contact (phase-9 finding). Only genuine
        // crossing (disc > 0 and the quadratic has a second root inside the interval) penetrates.
        double speed = translation.length();
        double tPen;
        if (sq <= 1e-12) {
            tPen = Double.NaN;                 // exact/near tangency: contact only
        } else {
            tPen = tContact + eps / speed;     // genuine crossing -> penetration after eps gap
            if (tPen > 1.0) tPen = Double.NaN;
        }
        return SweepResult.hit(tContact, tPen, n);
    }

    // ---- Sphere / Box (conservative advancement with exact sphere-box distance) ----
    public SweepResult sweepSphereBox(Vector3 center, double radius, Vector3 translation, AABB box) {
        double speed = translation.length();
        if (speed == 0) {
            CollisionResult r = staticDetector.sphereBox(center, radius, box);
            if (r.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(r.normal());
            if (r.state() == CollisionState.TOUCHING) return SweepResult.hit(0.0, Double.NaN, r.normal());
            return SweepResult.noHit();
        }
        double eps = tol.lengthEpsilon(Math.max(radius, box.size().length()));
        Vector3 unit = translation.divide(speed);
        double t = 0.0;
        double tContact = Double.NaN;

        // PHASE-12 fix: the old 256-step cap could stop before traversing a long translation,
        // missing a mid-window penetration (false negative). Advance conservatively by gap/speed
        // (Lipschitz distance-to-box) and only terminate on t>1; the hard cap is a safety net.
        int iterations = 0;
        while (t <= 1.0 && iterations < 1_000_000) {
            iterations++;
            Vector3 c = center.add(translation.scale(t));
            Vector3 closest = box.closestPoint(c);
            double dist = c.distance(closest);
            double gap = dist - radius;

            if (gap <= 0) {
                if (Double.isNaN(tContact)) tContact = t;
                CollisionResult sr = staticDetector.sphereBox(c, radius, box);
                if (sr.state() == CollisionState.PENETRATING) {
                    return SweepResult.hit(tContact, t, sr.normal() != null ? sr.normal() : closest.subtract(c).normalize(tol));
                }
                Vector3 n = dist > 1e-12 ? closest.subtract(c).divide(dist) : sr.normal();
                if (n == null) n = closest.subtract(c).normalize(tol);
                if (n == null || unit.dot(n) <= 1e-12) {
                    return SweepResult.noHit(); // tangential / moving away
                }
                // Moving INTO the box at tangency: penetration is immediate. No tiny-step loop
                // needed - jump a small conservative fraction of the remaining interval.
                double step = Math.max(1e-7, eps / speed);
                t += step;
                if (t > 1.0) break;
                Vector3 c2 = center.add(translation.scale(t));
                CollisionResult sr2 = staticDetector.sphereBox(c2, radius, box);
                if (sr2.state() == CollisionState.PENETRATING) {
                    return SweepResult.hit(tContact, t, sr2.normal() != null ? sr2.normal() : n);
                }
            } else {
                t += gap / speed;
            }
        }

        // final position check (covers the case where contact occurs exactly at t=1)
        Vector3 cf = center.add(translation);
        CollisionResult rf = staticDetector.sphereBox(cf, radius, box);
        if (rf.state() == CollisionState.PENETRATING) {
            return SweepResult.hit(Double.isNaN(tContact) ? 1.0 : tContact, 1.0, rf.normal());
        }
        if (rf.state() == CollisionState.TOUCHING) {
            return SweepResult.hit(Double.isNaN(tContact) ? 1.0 : tContact, Double.NaN, rf.normal());
        }
        return SweepResult.noHit();
    }

    // ---- OBB / OBB swept SAT ----
    public SweepResult sweepObbObb(OBB a, Vector3 translation, OBB b) {
        Vector3[] aa = a.axes(), ab = b.axes();
        Vector3 d0 = b.center().subtract(a.center());
        List<Vector3> axes = new ArrayList<>(15);
        for (Vector3 v : aa) axes.add(v);
        for (Vector3 v : ab) axes.add(v);
        for (Vector3 va : aa) for (Vector3 vb : ab) {
            Vector3 c = va.cross(vb);
            if (c.lengthSquared() > 1e-20) axes.add(c.normalize(tol));
        }
        double tEnter = 0.0, tExit = 1.0;
        Vector3 bestNormal = null;
        boolean separated = false;
        for (Vector3 axis : axes) {
            double ra = Math.abs(aa[0].dot(axis)) * a.halfExtents().x() + Math.abs(aa[1].dot(axis)) * a.halfExtents().y() + Math.abs(aa[2].dot(axis)) * a.halfExtents().z();
            double rb = Math.abs(ab[0].dot(axis)) * b.halfExtents().x() + Math.abs(ab[1].dot(axis)) * b.halfExtents().y() + Math.abs(ab[2].dot(axis)) * b.halfExtents().z();
            double R = ra + rb;
            double c0 = d0.dot(axis);
            double v = translation.dot(axis);
            // need |c0 - v*t| <= R  (relative center b - a moves by -v? we define d(t) = (b.center - (a.center + v*t)).dot(axis) = c0 - v*t)
            double lo, hi;
            if (Math.abs(v) < 1e-300) {
                if (Math.abs(c0) > R) { separated = true; break; }
                continue;
            }
            double tA = (c0 - R) / v;
            double tB = (c0 + R) / v;
            lo = Math.min(tA, tB); hi = Math.max(tA, tB);
            if (lo > tEnter) {
                tEnter = lo;
                // normal along axis opposing motion of A relative to B: if v>0 (A moves toward +axis while B at +c0), entry is at c0 - v*t = +R? 
                double cAt = c0 - v * tEnter;
                bestNormal = cAt > 0 ? axis.negate() : axis;
            }
            tExit = Math.min(tExit, hi);
            if (tEnter > tExit) { separated = true; break; }
        }
        if (separated) return SweepResult.noHit();
        if (tEnter > 1.0 || tExit < 0.0) return SweepResult.noHit();
        double t = Math.max(0.0, tEnter);
        if (t > 1.0) return SweepResult.noHit();
        CollisionResult at0 = staticDetector.obbObb(a, b);
        if (at0.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(at0.normal());
        double scale = Math.max(a.halfExtents().length(), b.halfExtents().length());
        double eps = tol.lengthEpsilon(scale);
        double speed = translation.length();
        double tPen = speed > 0 ? t + eps / speed : Double.NaN;
        if (!Double.isNaN(tPen) && tPen > 1.0) tPen = Double.NaN;
        if (bestNormal == null) bestNormal = new Vector3(0, 1, 0);
        return SweepResult.hit(t, tPen, bestNormal);
    }
}
