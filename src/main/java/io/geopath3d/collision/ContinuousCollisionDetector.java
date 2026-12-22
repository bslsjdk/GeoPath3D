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

    // ---- Sphere / Box: ANALYTIC time-partition CCD (PHASE-13) ----
    // No iterative advancement, no fixed minimum step. c(t)=center+translation*t, t in [0,1].
    // Partition times where the closest point on the AABB changes face (c_i crosses bmin_i/bmax_i).
    // Within each interval the outside-axis set is constant, so d^2(t)-r^2 = A t^2 + B t + C.
    // Solve F(t)<=0 there with a numerically stable quadratic; earliest event wins.
    public SweepResult sweepSphereBox(Vector3 center, double radius, Vector3 translation, AABB box) {
        if (!finiteV(center) || !finiteV(translation) || !Double.isFinite(radius) || radius < 0 || box == null)
            return SweepResult.unsupported("non-finite sphere-box input");
        double[] c0 = {center.x(), center.y(), center.z()};
        double[] v = {translation.x(), translation.y(), translation.z()};
        double[] bmin = {box.minX(), box.minY(), box.minZ()};
        double[] bmax = {box.maxX(), box.maxY(), box.maxZ()};
        double speed = Math.sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);

        // initial overlap / tangency at t=0
        CollisionResult init = staticDetector.sphereBox(center, radius, box);
        if (init.state() == CollisionState.PENETRATING) return SweepResult.initialOverlap(init.normal());
        if (init.state() == CollisionState.TOUCHING) {
            // PHASE-14 fix: sphereBox normal n = (closest - center)/dist points FROM the sphere
            // centre TOWARD the box (verified in CollisionDetector.sphereBox). Hence
            //   v·n > 0  => approaching the box  => penetration follows contact at t=0
            //   v·n < 0  => receding from the box => no subsequent penetration
            //   v·n ≈ 0  => pure tangential slide => contact only (NaN penetration)
            Vector3 n0 = init.normal();
            if (n0 == null || !finiteV(n0)) return SweepResult.unsupported("undefined tangent normal");
            double vn = translation.dot(n0);
            double vnScale = translation.length() * n0.length();
            double vnTol = 1e-12 * Math.max(1.0, vnScale);
            if (vn > vnTol) {
                // approaching: finite penetration time (starts at 0) -> collision under both policies
                return SweepResult.hit(0.0, 0.0, n0);
            }
            if (vn < -vnTol) {
                return SweepResult.noHit(); // receding
            }
            // tangential: pure contact, no penetration -> NaN penetration time
            return SweepResult.hit(0.0, Double.NaN, n0);
        }
        if (speed == 0) return SweepResult.noHit();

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
        // dedupe with a relative tolerance
        java.util.List<Double> uniq = new java.util.ArrayList<>();
        for (double t : ts) {
            if (uniq.isEmpty() || Math.abs(t - uniq.get(uniq.size()-1)) > 1e-12 * Math.max(1, Math.abs(t)))
                uniq.add(t);
        }

        double bestT = Double.POSITIVE_INFINITY;
        boolean bestPenetrating = false;
        Vector3 bestNormal = null;
        for (int k = 0; k + 1 < uniq.size(); k++) {
            double ta = uniq.get(k), tb = uniq.get(k+1);
            if (tb - ta <= 1e-14) continue;
            double tm = 0.5*(ta+tb);
            double A = 0, B = 0, C = 0;
            for (int i = 0; i < 3; i++) {
                double ci = c0[i] + v[i]*tm;
                if (ci < bmin[i] || ci > bmax[i]) {
                    double q = ci < bmin[i] ? bmin[i] : bmax[i];
                    A += v[i]*v[i];
                    B += 2*v[i]*(c0[i]-q);
                    C += (c0[i]-q)*(c0[i]-q);
                }
            }
            C -= radius*radius;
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
     * NO_ROOT only when reliably proven F>0; ROOT_FOUND only after residual verification;
     * NUMERICALLY_UNCERTAIN otherwise (caller must propagate as UNSUPPORTED, never NO_CONTACT).
     */
    private IntervalSolve solveInterval(double A, double B, double C, double lo, double hi) {
        if (!Double.isFinite(A) || !Double.isFinite(B) || !Double.isFinite(C)
                || !Double.isFinite(lo) || !Double.isFinite(hi))
            return IntervalSolve.uncertain("non-finite coefficients/bounds");
        double scale = Math.max(1.0, Math.max(Math.abs(A), Math.max(Math.abs(B), Math.abs(C))));
        // scale-normalised coefficients: detect overflow in B^2 and 4AC
        double aN=A/scale, bN=B/scale, cN=C/scale;
        double zero = 1e-13; // on normalised coefficients
        double normLo=lo/Math.max(1.0,Math.abs(hi)); // keep residual check scale-aware
        double[] roots = new double[2];
        int nr;
        if (Math.abs(aN) <= zero) {
            if (Math.abs(bN) <= zero) {
                if (cN <= zero) {
                    // F(t)=C<=0 throughout this interval (centre inside/on box on all axes):
                    // this is a whole-interval overlap, NOT a root of a quadratic. No residual check.
                    boolean pen = cN < -zero;
                    return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, lo, pen, null, C);
                }
                return IntervalSolve.noRoot();
            }
            double r = -C / B;
            if (!Double.isFinite(r)) return IntervalSolve.uncertain("linear root non-finite");
            nr = 1; roots[0] = r;
        } else {
            double disc = bN*bN - 4*aN*cN;
            if (!Double.isFinite(disc)) return IntervalSolve.uncertain("discriminant overflow");
            if (disc < -zero) return IntervalSolve.noRoot(); // reliably no real root, F>0 (A>0)
            if (Math.abs(disc) <= zero) {
                double r = -B / (2*A); // near-double root
                if (!Double.isFinite(r)) return IntervalSolve.uncertain("double root non-finite");
                nr = 2; roots[0] = roots[1] = r;
            } else {
                double sq = Math.sqrt(disc);
                double q = -0.5 * (bN + (bN >= 0 ? sq : -sq));
                if (q == 0 || !Double.isFinite(q)) return IntervalSolve.uncertain("degenerate q");
                double r1 = (q) / aN, r2 = (cN) / q;
                if (!Double.isFinite(r1) || !Double.isFinite(r2))
                    return IntervalSolve.uncertain("quadratic root non-finite");
                if (r1 > r2) { double tmp=r1; r1=r2; r2=tmp; }
                roots[0]=r1; roots[1]=r2; nr=2;
            }
        }
        double spanTol = 1e-12 * Math.max(1.0, Math.abs(hi-lo));
        if (nr == 1) {
            boolean pen;
            double tHit;
            if (B > 0) { tHit = Math.max(lo, roots[0]); pen = hi > roots[0] + spanTol; }
            else { tHit = Math.min(hi, roots[0]); pen = lo < roots[0] - spanTol; }
            if (tHit < lo - spanTol || tHit > hi + spanTol)
                return IntervalSolve.noRoot(); // root outside interval
            if (!pen && Math.abs(tHit - roots[0]) > spanTol)
                return IntervalSolve.uncertain("linear root/interval mismatch");
            return verify(Math.max(lo, Math.min(hi, tHit)), pen, A, B, C, scale, lo, hi, "linear");
        }
        double r1=roots[0], r2=roots[1];
        double enter = Math.max(lo, r1), exit = Math.min(hi, r2);
        if (exit < enter - spanTol) return IntervalSolve.noRoot();
        boolean pen = exit - enter > spanTol;
        double tHit = Math.max(lo, Math.min(hi, r1));
        if (tHit < lo - spanTol || tHit > hi + spanTol)
            return IntervalSolve.uncertain("quadratic root/interval mismatch");
        return verify(tHit, pen, A, B, C, scale, lo, hi, "quadratic");
    }

    /** Residual check: R(t)=A t^2+B t+C must be within tolerance of 0 for a found root. */
    private IntervalSolve verify(double t, boolean pen, double A, double B, double C,
                                 double scale, double lo, double hi, String kind) {
        double R = A*t*t + B*t + C;
        if (!Double.isFinite(R)) return IntervalSolve.uncertain("residual non-finite (" + kind + ")");
        // If t is the interval start and F<0 there, the interval began already overlapping;
        // t is a boundary (not a quadratic root) so a nonzero residual is legal. The earliest
        // true contact is reported by an earlier interval. Accept without residual check.
        if (Math.abs(t - lo) <= 1e-12 * Math.max(1.0, Math.abs(lo)) && R < 0)
            return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, t, true, null, R);
        double tolerance = 1e-9 * scale * Math.max(1.0, t*t + Math.abs(t) + 1.0);
        if (Math.abs(R) > tolerance)
            return IntervalSolve.uncertain("residual too large: " + R + " tol=" + tolerance + " (" + kind + ")");
        return new IntervalSolve(IntervalSolveStatus.ROOT_FOUND, t, pen, null, R);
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
