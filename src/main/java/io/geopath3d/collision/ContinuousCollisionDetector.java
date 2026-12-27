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

    // ---- PHASE-38: allocation-free AABB sweep (same math as sweepAabb) ----

    /** Result code of {@link #sweepAabbFast}: the moving box never touches the static box. */
    public static final int SWEEP_NO_HIT = 0;
    /** Hit, but not a collision under the given policy (touching allowed). */
    public static final int SWEEP_HIT_NOT_COLLISION = 1;
    /** The sweep collides under the given policy. */
    public static final int SWEEP_COLLIDES = 2;
    /** The sweep cannot be classified (unsupported tangent configuration). */
    public static final int SWEEP_UNSUPPORTED = 3;

    private static final ThreadLocal<double[]> SWEEP_AMIN = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> SWEEP_AMAX = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> SWEEP_BMIN = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> SWEEP_BMAX = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> SWEEP_D = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> SWEEP_N = ThreadLocal.withInitial(() -> new double[4]);

    /**
     * PHASE-38: allocation-free equivalent of {@link #sweepAabb(AABB, Vector3, AABB, ContactPolicy)}
     * for a moving box and a static box given as doubles. Returns one of the SWEEP_* codes;
     * out[0] receives tContact when the result is a hit and out[1] receives an unsupported
     * sub-code (1 undefined tangent normal, 2 no reliable normal direction, 3 translation
     * magnitude overflows, 4 ambiguous tangent direction).
     */
    public int sweepAabbFast(double aminX, double aminY, double aminZ,
                             double amaxX, double amaxY, double amaxZ,
                             double tx, double ty, double tz,
                             double bminX, double bminY, double bminZ,
                             double bmaxX, double bmaxY, double bmaxZ,
                             ContactPolicy policy, double[] out) {
        double[] amin = SWEEP_AMIN.get(), amax = SWEEP_AMAX.get();
        double[] bmin = SWEEP_BMIN.get(), bmax = SWEEP_BMAX.get(), d = SWEEP_D.get();
        amin[0] = aminX; amin[1] = aminY; amin[2] = aminZ;
        amax[0] = amaxX; amax[1] = amaxY; amax[2] = amaxZ;
        bmin[0] = bminX; bmin[1] = bminY; bmin[2] = bminZ;
        bmax[0] = bmaxX; bmax[1] = bmaxY; bmax[2] = bmaxZ;
        d[0] = tx; d[1] = ty; d[2] = tz;
        double tEnter = 0.0, tExit = 1.0;
        int enterAxis = -1;
        double enterSign = 0.0;
        for (int i = 0; i < 3; i++) {
            if (Math.abs(d[i]) < 1e-300) {
                if (amax[i] < bmin[i] || amin[i] > bmax[i]) return SWEEP_NO_HIT;
                continue;
            }
            double t1 = (bmin[i] - amax[i]) / d[i];
            double t2 = (bmax[i] - amin[i]) / d[i];
            if (t1 > t2) { double tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tEnter) { tEnter = t1; enterAxis = i; enterSign = d[i] > 0 ? -1.0 : 1.0; }
            tExit = Math.min(tExit, t2);
            if (tEnter > tExit) return SWEEP_NO_HIT;
        }
        double lenA = Math.sqrt((amaxX - aminX) * (amaxX - aminX)
                + (amaxY - aminY) * (amaxY - aminY) + (amaxZ - aminZ) * (amaxZ - aminZ));
        double lenB = Math.sqrt((bmaxX - bminX) * (bmaxX - bminX)
                + (bmaxY - bminY) * (bmaxY - bminY) + (bmaxZ - bminZ) * (bmaxZ - bminZ));
        double scale = Math.max(lenA, lenB);
        double eps = tol.lengthEpsilon(scale);
        double speed = Math.sqrt(tx * tx + ty * ty + tz * tz);
        if (speed == 0.0) {
            double[] n = SWEEP_N.get();
            int st = boxBoxStateFast(amin, amax, bmin, bmax, n);
            if (st == 2) { out[0] = 0.0; return SWEEP_COLLIDES; }
            if (st == 1) {
                out[0] = 0.0;
                return policy == ContactPolicy.TOUCHING_IS_COLLISION ? SWEEP_COLLIDES : SWEEP_HIT_NOT_COLLISION;
            }
            return SWEEP_NO_HIT;
        }
        if (tExit < 0.0 || tEnter > 1.0) return SWEEP_NO_HIT;
        if (tEnter < 0.0) tEnter = 0.0;
        if (tEnter > 1.0) return SWEEP_NO_HIT;
        // PHASE-16: distinguish genuine penetration from a grazing/tangent contact.
        double penLo = 0.0, penHi = 1.0;
        boolean penPossible = true;
        for (int i = 0; i < 3; i++) {
            double lo, hi;
            if (Math.abs(d[i]) < 1e-300) {
                double ov = Math.min(amax[i], bmax[i]) - Math.max(amin[i], bmin[i]);
                if (ov <= eps) { penPossible = false; break; }
                lo = 0.0; hi = 1.0;
            } else {
                double u1 = (bmin[i] - amax[i]) / d[i];
                double u2 = (bmax[i] - amin[i]) / d[i];
                lo = Math.min(u1, u2); hi = Math.max(u1, u2);
            }
            penLo = Math.max(penLo, lo);
            penHi = Math.min(penHi, hi);
        }
        if (!penPossible || penLo >= penHi) {
            // grazing/tangent contact only: no penetration anywhere in [0,1]
            out[0] = tEnter;
            return policy == ContactPolicy.TOUCHING_IS_COLLISION ? SWEEP_COLLIDES : SWEEP_HIT_NOT_COLLISION;
        }
        // initial state: if already overlapping at t=0 with depth > eps, report initial overlap
        double[] n = SWEEP_N.get();
        int st0 = boxBoxStateFast(amin, amax, bmin, bmax, n);
        if (st0 == 2) { out[0] = 0.0; return SWEEP_COLLIDES; }
        if (st0 == 1) {
            // PHASE-16: a body resting on a surface and moving tangentially or away is not a
            // collision; classify by the direction cosine against the contact normal.
            double n0x = n[0], n0y = n[1], n0z = n[2];
            double sp = stableNorm(tx, ty, tz);
            if (!Double.isFinite(sp)) { out[1] = 3; return SWEEP_UNSUPPORTED; }
            if (sp == 0) {
                out[0] = 0.0;
                return policy == ContactPolicy.TOUCHING_IS_COLLISION ? SWEEP_COLLIDES : SWEEP_HIT_NOT_COLLISION;
            }
            double dirX = tx / sp, dirY = ty / sp, dirZ = tz / sp;
            double vn = dirX * n0x + dirY * n0y + dirZ * n0z;
            double angTol = 1e-12;
            if (vn > angTol) { out[0] = 0.0; return SWEEP_COLLIDES; }   // approaching
            if (vn < -angTol) return SWEEP_NO_HIT;                      // separating
            if (vn == 0.0) {
                out[0] = 0.0;
                return policy == ContactPolicy.TOUCHING_IS_COLLISION ? SWEEP_COLLIDES : SWEEP_HIT_NOT_COLLISION;
            }
            out[1] = 4;
            return SWEEP_UNSUPPORTED;
        }
        double tContact = tEnter;
        double tPenStart = Math.max(tContact, penLo);
        double tPen = tPenStart + (speed > 0 ? eps / speed : Double.POSITIVE_INFINITY);
        if (tPen > 1.0) tPen = Double.NaN;
        out[0] = tContact;
        if (policy == ContactPolicy.TOUCHING_IS_COLLISION) return SWEEP_COLLIDES;
        if (Double.isNaN(tPen)) return SWEEP_HIT_NOT_COLLISION;
        return SWEEP_COLLIDES;
    }

    /**
     * Same state and normal rules as CollisionDetector.boxBox for two axis-aligned boxes given
     * as 3-double arrays. Returns 0 separated, 1 touching, 2 penetrating; writes the contact
     * normal into n[0..2] when the boxes overlap.
     */
    private int boxBoxStateFast(double[] amin, double[] amax, double[] bmin, double[] bmax, double[] n) {
        double dx = Math.max(amin[0] - bmax[0], bmin[0] - amax[0]);
        double dy = Math.max(amin[1] - bmax[1], bmin[1] - amax[1]);
        double dz = Math.max(amin[2] - bmax[2], bmin[2] - amax[2]);
        double lenA = Math.sqrt((amax[0] - amin[0]) * (amax[0] - amin[0])
                + (amax[1] - amin[1]) * (amax[1] - amin[1]) + (amax[2] - amin[2]) * (amax[2] - amin[2]));
        double lenB = Math.sqrt((bmax[0] - bmin[0]) * (bmax[0] - bmin[0])
                + (bmax[1] - bmin[1]) * (bmax[1] - bmin[1]) + (bmax[2] - bmin[2]) * (bmax[2] - bmin[2]));
        double scale = Math.max(Math.max(lenA, lenB), 1.0);
        double eps = tol.lengthEpsilon(scale);
        double acx = amin[0] + (amax[0] - amin[0]) * 0.5;
        double acy = amin[1] + (amax[1] - amin[1]) * 0.5;
        double acz = amin[2] + (amax[2] - amin[2]) * 0.5;
        double bcx = bmin[0] + (bmax[0] - bmin[0]) * 0.5;
        double bcy = bmin[1] + (bmax[1] - bmin[1]) * 0.5;
        double bcz = bmin[2] + (bmax[2] - bmin[2]) * 0.5;
        boolean overlapping = dx <= 0 && dy <= 0 && dz <= 0;
        if (overlapping) {
            double pen = -Math.max(dx, Math.max(dy, dz));
            n[0] = 0; n[1] = 0; n[2] = 0;
            if (dx >= dy && dx >= dz) n[0] = acx < bcx ? 1 : -1;
            else if (dy >= dx && dy >= dz) n[1] = acy < bcy ? 1 : -1;
            else n[2] = acz < bcz ? 1 : -1;
            return pen > eps ? 2 : 1;
        }
        double ox = Math.max(0, dx), oy = Math.max(0, dy), oz = Math.max(0, dz);
        double g = Math.sqrt(ox * ox + oy * oy + oz * oz);
        if (g <= eps) {
            n[0] = dx > 0 ? 1 : 0; n[1] = dy > 0 ? 1 : 0; n[2] = dz > 0 ? 1 : 0;
            if (n[0] == 0 && n[1] == 0 && n[2] == 0) {
                double cdx = acx - bcx, cdy = acy - bcy, cdz = acz - bcz;
                double ax = Math.abs(cdx), ay = Math.abs(cdy), az = Math.abs(cdz);
                if (ax >= ay && ax >= az) { n[0] = cdx >= 0 ? 1 : -1; n[1] = 0; n[2] = 0; }
                else if (ay >= az) { n[0] = 0; n[1] = cdy >= 0 ? 1 : -1; n[2] = 0; }
                else { n[0] = 0; n[1] = 0; n[2] = cdz >= 0 ? 1 : -1; }
            }
            return 1;
        }
        return 0;
    }

    /** PHASE-38: primitive-coordinate variant of {@link #stableNorm(Vector3)}. */
    private static double stableNorm(double x, double y, double z) {
        double ax = Math.abs(x), ay = Math.abs(y), az = Math.abs(z);
        double m = Math.max(ax, Math.max(ay, az));
        if (m == 0) return 0.0;
        if (!Double.isFinite(m)) return Double.POSITIVE_INFINITY;
        double sx = x / m, sy = y / m, sz = z / m;
        return m * Math.hypot(sx, Math.hypot(sy, sz));
    }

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
        // PHASE-16: distinguish genuine penetration (positive overlap volume on all axes at some
        // t in [0,1]) from a grazing/tangent contact (zero thickness on some axis). A player box
        // resting on the floor has exactly zero y-overlap with the floor block; walking along it
        // is a tangential slide, not a collision. Only report penetration if an open interval
        // with positive overlap on EVERY axis exists inside [0,1].
        double penLo = 0.0, penHi = 1.0;
        boolean penPossible = true;
        for (int i = 0; i < 3; i++) {
            double lo, hi;
            if (Math.abs(d[i]) < 1e-300) {
                double ov = Math.min(amax[i], bmax[i]) - Math.max(amin[i], bmin[i]);
                if (ov <= eps) { penPossible = false; break; }
                lo = 0.0; hi = 1.0;
            } else {
                double u1 = (bmin[i] - amax[i]) / d[i];
                double u2 = (bmax[i] - amin[i]) / d[i];
                lo = Math.min(u1, u2); hi = Math.max(u1, u2);
            }
            penLo = Math.max(penLo, lo);
            penHi = Math.min(penHi, hi);
        }
        if (!penPossible || penLo >= penHi) {
            // grazing/tangent contact only: no penetration anywhere in [0,1]
            return SweepResult.hit(tEnter, Double.NaN, contactNormal(enterAxis, enterSign));
        }
        // initial state: if already overlapping at t=0 with depth > eps, report initial overlap
        CollisionResult at0 = staticDetector.boxBox(a, b);
        if (at0.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(at0.normal());
        if (at0.state() == CollisionState.TOUCHING) {
            // PHASE-16: a body resting on a surface (start tangency) and moving tangentially or
            // away must NOT be reported as penetration. Classify by the direction cosine against
            // the contact normal, same contract as sphere-box (PHASE-15). A body standing on the
            // floor and walking horizontally is the everyday Minecraft case.
            Vector3 n0 = at0.normal();
            if (n0 == null || !finiteV(n0)) return SweepResult.unsupported("undefined tangent normal");
            double n0Len = stableNorm(n0);
            if (!(n0Len > 0) || !Double.isFinite(n0Len))
                return SweepResult.unsupported("tangent normal has no reliable direction");
            double sp = stableNorm(translation);
            if (!Double.isFinite(sp)) return SweepResult.unsupported("translation magnitude overflows");
            if (sp == 0) return SweepResult.hit(0.0, Double.NaN, n0);
            Vector3 dir = new Vector3(translation.x() / sp, translation.y() / sp, translation.z() / sp);
            Vector3 unitN = new Vector3(n0.x() / n0Len, n0.y() / n0Len, n0.z() / n0Len);
            double vn = dir.dot(unitN);
            double angTol = 1e-12;
            if (vn > angTol) return SweepResult.hit(0.0, 0.0, n0); // approaching
            if (vn < -angTol) return SweepResult.noHit();          // separating
            if (vn == 0.0) return SweepResult.hit(0.0, Double.NaN, n0); // tangential slide
            return SweepResult.unsupported("tangent direction numerically ambiguous (v.n=" + vn + ")");
        }
        Vector3 normal = contactNormal(enterAxis, enterSign);
        double tContact = tEnter;
        // penetration threshold: first time positive overlap exists on all axes, plus eps/speed
        double tPenStart = Math.max(tContact, penLo);
        double tPen = tPenStart + (speed > 0 ? eps / speed : Double.POSITIVE_INFINITY);
        if (tPen > 1.0) tPen = Double.NaN;
        if (policy == ContactPolicy.TOUCHING_IS_COLLISION) return SweepResult.hit(tContact, tContact, normal);
        if (Double.isNaN(tPen)) return SweepResult.hit(tContact, Double.NaN, normal);
        return SweepResult.hit(tContact, tPen, normal);
    }

    private static Vector3 contactNormal(int enterAxis, double enterSign) {
        if (enterAxis < 0) return new Vector3(0, 0, 0);
        return switch (enterAxis) {
            case 0 -> new Vector3(enterSign, 0, 0);
            case 1 -> new Vector3(0, enterSign, 0);
            default -> new Vector3(0, 0, enterSign);
        };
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

    // ---- Sphere / Box: ANALYTIC time-partition CCD (PHASE-13) ----
    // No iterative advancement, no fixed minimum step. c(t)=center+translation*t, t in [0,1].
    // Partition times where the closest point on the AABB changes face (c_i crosses bmin_i/bmax_i).
    // Within each interval the outside-axis set is constant, so d^2(t)-r^2 = A t^2 + B t + C.
    // Solve F(t)<=0 there with error-bounded quadratic; earliest event wins.
    public SweepResult sweepSphereBox(Vector3 center, double radius, Vector3 translation, AABB box) {
        if (!finiteV(center) || !finiteV(translation) || !Double.isFinite(radius) || radius < 0 || box == null)
            return SweepResult.unsupported("non-finite sphere-box input");
        double[] c0 = {center.x(), center.y(), center.z()};
        double[] v = {translation.x(), translation.y(), translation.z()};
        double[] bmin = {box.minX(), box.minY(), box.minZ()};
        double[] bmax = {box.maxX(), box.maxY(), box.maxZ()};
        double speed = stableNorm(translation);

        // initial overlap / tangency at t=0
        CollisionResult init = staticDetector.sphereBox(center, radius, box);
        if (init.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(init.normal());
        if (init.state() == CollisionState.TOUCHING) {
            // PHASE-15: stable direction classification (no overflowing length/product).
            Vector3 n0 = init.normal();
            if (n0 == null || !finiteV(n0)) return SweepResult.unsupported("undefined tangent normal");
            double n0Len = stableNorm(n0);
            if (!(n0Len > 0) || !Double.isFinite(n0Len))
                return SweepResult.unsupported("tangent normal has no reliable direction");
            if (speed == 0) {
                // zero translation: pure static tangency contact
                return SweepResult.hit(0.0, Double.NaN, n0);
            }
            if (!Double.isFinite(speed)) return SweepResult.unsupported("translation magnitude overflows");
            Vector3 dir = new Vector3(translation.x()/speed, translation.y()/speed, translation.z()/speed);
            Vector3 unitN = new Vector3(n0.x()/n0Len, n0.y()/n0Len, n0.z()/n0Len);
            double vn = dir.dot(unitN); // direction cosine in [-1,1]
            double angTol = 1e-12;
            if (vn > angTol) return SweepResult.hit(0.0, 0.0, n0); // approaching
            if (vn < -angTol) return SweepResult.noHit();          // receding
            if (vn == 0.0) return SweepResult.hit(0.0, Double.NaN, n0); // exact tangential slide
            // within the ambiguous band: cannot reliably distinguish tangential vs slight approach
            return SweepResult.unsupported("tangent direction numerically ambiguous (v.n=" + vn + ")");
        }
        if (speed == 0) return SweepResult.noHit();
        if (!Double.isFinite(speed)) return SweepResult.unsupported("translation magnitude overflows");

        // partition breakpoints in (0,1)
        double[] breaks = new double[8];
        int nb = 0;
        breaks[nb++] = 0.0; breaks[nb++] = 1.0;
        for (int i = 0; i < 3; i++) {
            if (v[i] == 0) continue;
            double tMin = (bmin[i]-c0[i])/v[i];
            double tMax = (bmax[i]-c0[i])/v[i];
            if (tMin > 0 && tMin < 1) breaks[nb++] = tMin;
            if (tMax > 0 && tMax < 1) breaks[nb++] = tMax;
        }
        double[] ts = java.util.Arrays.copyOf(breaks, nb);
        java.util.Arrays.sort(ts);
        // PHASE-15: dedupe ONLY exact-equal breakpoints. Distinct doubles are distinguishable
        // intervals and must not be merged by a fixed absolute threshold (case C).
        java.util.List<Double> uniq = new java.util.ArrayList<>();
        for (double t : ts) {
            if (uniq.isEmpty() || t != uniq.get(uniq.size()-1)) uniq.add(t);
        }

        double bestT = Double.POSITIVE_INFINITY;
        boolean bestPenetrating = false;
        Vector3 bestNormal = null;
        for (int k = 0; k + 1 < uniq.size(); k++) {
            double ta = uniq.get(k), tb = uniq.get(k+1);
            if (!(tb > ta)) continue; // only truly zero-width (equal endpoints)
            double tm = 0.5*(ta+tb);
            if (!(tm > ta && tm < tb)) tm = Math.nextUp(ta); // midpoint must stay interior
            if (!(tm > ta && tm < tb))
                return SweepResult.unsupported("interval too narrow to sample midpoint: [" + ta + "," + tb + "]");
            // PHASE-15: coefficients are computed in a shifted/scaled frame so that v^2 and
            // (c0-q) do not overflow or underflow; the interval is solved on a normalised scale.
            double A = 0, B = 0, C = 0;
            boolean axisOverflow = false;
            for (int i = 0; i < 3; i++) {
                double ci = c0[i] + v[i]*tm;
                if (ci < bmin[i] || ci > bmax[i]) {
                    double q = ci < bmin[i] ? bmin[i] : bmax[i];
                    double vi = v[i], di = c0[i] - q;
                    double aTerm = vi*vi, bTerm = 2*vi*di, cTerm = di*di;
                    if (!Double.isFinite(aTerm) || !Double.isFinite(bTerm) || !Double.isFinite(cTerm))
                        axisOverflow = true;
                    A += aTerm; B += bTerm; C += cTerm;
                }
            }
            C -= radius*radius;
            if (axisOverflow || !Double.isFinite(A) || !Double.isFinite(B) || !Double.isFinite(C))
                return SweepResult.unsupported("sphere-box coefficients overflow at interval [" + ta + "," + tb + "]");
            IntervalSolve iv = solveInterval(A, B, C, ta, tb);
            if (iv.status == IntervalSolveStatus.NO_ROOT) continue;
            if (iv.status == IntervalSolveStatus.NUMERICALLY_UNCERTAIN)
                return SweepResult.unsupported("sphere-box interval numerically uncertain: " + iv.reason);
            double tHit = iv.t;
            boolean penetrating = iv.penetrating;
            if (tHit < bestT || (tHit == bestT && penetrating && !bestPenetrating)) {
                bestT = tHit; bestPenetrating = penetrating;
                Vector3 cHit = center.add(translation.scale(tHit));
                Vector3 closest = box.closestPoint(cHit);
                Vector3 nrm = cHit.subtract(closest);
                if (nrm.length() > 1e-12) nrm = nrm.normalize(tol);
                else nrm = init.normal() != null ? init.normal() : translation.scale(-1).normalize(tol);
                bestNormal = nrm;
            }
        }
        if (Double.isInfinite(bestT)) return SweepResult.noHit();
        // PENETRATING -> finite tPenetration; TOUCHING -> NaN (ContactPolicy semantics preserved).
        return SweepResult.hit(bestT, bestPenetrating ? bestT : Double.NaN, bestNormal);
    }

    // ---- PHASE-14: explicit interval-solve status (no silent NO_ROOT on numerical ambiguity) ----
    private enum IntervalSolveStatus { NO_ROOT, ROOT_FOUND, NUMERICALLY_UNCERTAIN }
    private static final class IntervalSolve {
        final IntervalSolveStatus status;
        final double t;
        final boolean penetrating;
        final String reason;
        final double residual;
        IntervalSolve(IntervalSolveStatus s, double t, boolean p, String r, double res) {
            status=s; this.t=t; penetrating=p; reason=r; residual=res;
        }
        static IntervalSolve uncertain(String why) {
            return new IntervalSolve(IntervalSolveStatus.NUMERICALLY_UNCERTAIN, Double.NaN, false, why, Double.NaN);
        }
        static IntervalSolve noRoot() {
            return new IntervalSolve(IntervalSolveStatus.NO_ROOT, Double.NaN, false, null, Double.NaN);
        }
    }

    /**
     * Earliest t in [lo,hi] with F(t)=A t^2+B t+C <= 0 (A>=0), with EXPLICIT numeric status.
     * PHASE-15: discriminant is classified only when its SIGN is provable from an error bound;
     * a near-zero discriminant is NOT silently treated as a double root (it is re-evaluated in
     * higher precision, or reported NUMERICALLY_UNCERTAIN). Residual tolerance is built from the
     * magnitudes of the actual terms |A|t^2, |B||t|, |C|, never from the max coefficient alone.
     */
    private IntervalSolve solveInterval(double A, double B, double C, double lo, double hi) {
        if (!Double.isFinite(A) || !Double.isFinite(B) || !Double.isFinite(C)
                || !Double.isFinite(lo) || !Double.isFinite(hi) || !(hi > lo))
            return IntervalSolve.uncertain("non-finite coefficients/bounds");
        double scale = Math.max(Math.abs(A), Math.max(Math.abs(B), Math.abs(C)));
        if (scale == 0) {
            // F(t)=0 identically: contact across the interval (tangent), no strict penetration.
            return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, lo, false, null, 0.0);
        }
        final double EPS = Math.ulp(1.0);
        double aN = A / scale, bN = B / scale, cN = C / scale;
        double aErr = 16 * EPS; // coefficient is negligible relative to the dominant term
        if (Math.abs(aN) <= aErr) {
            if (Math.abs(bN) <= aErr) {
                // constant F ~ C: prove sign of C with its own scale (|C| already normalised)
                double cErr = 32 * EPS * Math.abs(cN) + 8 * EPS * EPS;
                if (cN < -cErr) {
                    return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, lo, true, null, C);
                }
                if (cN > cErr) return IntervalSolve.noRoot();
                // C ~ 0: zero over the whole interval -> pure contact, not penetration
                return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, lo, false, null, C);
            }
            double r = -C / B;
            if (!Double.isFinite(r)) return IntervalSolve.uncertain("linear root non-finite");
            return finishLinear(r, B, A, B, C, lo, hi);
        }
        // quadratic: discriminant with an explicit error bound
        double b2 = bN * bN, fourac = 4 * aN * cN;
        double disc = b2 - fourac;
        double discErr = 128 * EPS * (b2 + Math.abs(fourac)) + 16 * EPS * EPS;
        if (disc > discErr) {
            return finishQuadratic(aN, bN, cN, disc, A, B, C, lo, hi);
        }
        if (disc < -discErr) return IntervalSolve.noRoot(); // provably F>0 (A>0)
        // Ambiguous band: resolve sign in higher precision before classifying.
        java.math.BigDecimal bA = new java.math.BigDecimal(A);
        java.math.BigDecimal bB = new java.math.BigDecimal(B);
        java.math.BigDecimal bC = new java.math.BigDecimal(C);
        java.math.BigDecimal bD = bB.multiply(bB).subtract(
                new java.math.BigDecimal(4).multiply(bA).multiply(bC));
        int sign = bD.signum();
        if (sign < 0) return IntervalSolve.noRoot();
        if (sign == 0) {
            double r = -B / (2 * A);
            if (!Double.isFinite(r)) return IntervalSolve.uncertain("double root non-finite");
            return finishQuadratic(aN, bN, cN, 0.0, A, B, C, lo, hi);
        }
        // sign > 0: two real roots; compute sqrt in high precision
        java.math.MathContext mc = new java.math.MathContext(50);
        java.math.BigDecimal sq = bD.sqrt(mc);
        java.math.BigDecimal twoA = new java.math.BigDecimal(2).multiply(bA);
        double r1 = bB.negate().subtract(sq).divide(twoA, mc).doubleValue();
        double r2 = bB.negate().add(sq).divide(twoA, mc).doubleValue();
        if (r1 > r2) { double tmp = r1; r1 = r2; r2 = tmp; }
        return finishQuadraticRoots(r1, r2, A, B, C, lo, hi);
    }

    private IntervalSolve finishLinear(double r, double B, double A, double B0, double C,
                                       double lo, double hi) {
        double spanTol = 16 * Math.ulp(1.0) * Math.max(1.0, Math.max(Math.abs(lo), Math.abs(hi)));
        if (r < lo - spanTol || r > hi + spanTol) return IntervalSolve.noRoot();
        double tHit = Math.max(lo, Math.min(hi, r));
        boolean pen = (B > 0) ? (hi > r + spanTol) : (lo < r - spanTol);
        return verify(tHit, pen, A, B0, C, lo, hi, "linear");
    }

    private IntervalSolve finishQuadratic(double aN, double bN, double cN, double disc,
                                          double A, double B, double C, double lo, double hi) {
        if (disc == 0.0) {
            double r = -B / (2 * A);
            if (!Double.isFinite(r)) return IntervalSolve.uncertain("double root non-finite");
            return finishQuadraticRoots(r, r, A, B, C, lo, hi);
        }
        double sq = Math.sqrt(disc);
        double q = -0.5 * (bN + (bN >= 0 ? sq : -sq));
        if (q == 0 || !Double.isFinite(q)) return IntervalSolve.uncertain("degenerate q");
        double r1 = q / aN, r2 = cN / q;
        if (!Double.isFinite(r1) || !Double.isFinite(r2))
            return IntervalSolve.uncertain("quadratic root non-finite");
        if (r1 > r2) { double tmp = r1; r1 = r2; r2 = tmp; }
        return finishQuadraticRoots(r1, r2, A, B, C, lo, hi);
    }

    private IntervalSolve finishQuadraticRoots(double r1, double r2, double A, double B, double C,
                                               double lo, double hi) {
        double spanTol = 16 * Math.ulp(1.0) * Math.max(1.0, Math.max(Math.abs(lo), Math.abs(hi)));
        double enter = Math.max(lo, r1), exit = Math.min(hi, r2);
        if (exit < enter - spanTol) return IntervalSolve.noRoot();
        double penTol = 16 * Math.ulp(1.0) * Math.max(1.0, Math.max(Math.abs(enter), Math.abs(exit)));
        boolean pen = exit - enter > penTol;
        double tHit = Math.max(lo, Math.min(hi, r1));
        if (tHit < lo - spanTol || tHit > hi + spanTol)
            return IntervalSolve.uncertain("quadratic root/interval mismatch");
        return verify(tHit, pen, A, B, C, lo, hi, "quadratic");
    }

    /** Residual check with term-wise error bound (|A|t^2, |B||t|, |C|), not max coefficient. */
    private IntervalSolve verify(double t, boolean pen, double A, double B, double C,
                                 double lo, double hi, String kind) {
        double R = A * t * t + B * t + C;
        if (!Double.isFinite(R)) return IntervalSolve.uncertain("residual non-finite (" + kind + ")");
        // Interval already overlapping at its start: t=lo is a boundary, not a quadratic root.
        double loTol = 16 * Math.ulp(1.0) * Math.max(1.0, Math.abs(lo));
        if (Math.abs(t - lo) <= loTol && R < 0)
            return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, t, true, null, R);
        double termScale = Math.abs(A) * t * t + Math.abs(B) * Math.abs(t) + Math.abs(C);
        double tolerance = 64 * Math.ulp(1.0) * termScale + Double.MIN_NORMAL;
        if (Math.abs(R) > tolerance)
            return IntervalSolve.uncertain("residual too large: " + R + " tol=" + tolerance + " (" + kind + ")");
        return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, t, pen, null, R);
    }

    /** Overflow/underflow-safe Euclidean norm (scaling + Math.hypot). */
    private static double stableNorm(Vector3 v) {
        double ax = Math.abs(v.x()), ay = Math.abs(v.y()), az = Math.abs(v.z());
        double m = Math.max(ax, Math.max(ay, az));
        if (m == 0) return 0.0;
        if (!Double.isFinite(m)) return Double.POSITIVE_INFINITY;
        double sx = v.x()/m, sy = v.y()/m, sz = v.z()/m;
        return m * Math.hypot(sx, Math.hypot(sy, sz));
    }

    private static boolean finiteV(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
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
