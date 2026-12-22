package io.geopath3d.collision;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * Continuous collision detection for two bodies in relative motion (PHASE-9/10).
 *
 * PHASE-10 safety contract:
 *  - Motion capability comes from obstacle.motionOver(t0,t1); UNKNOWN => UNSUPPORTED (never
 *    silently treated as static).
 *  - Prediction error from obstacle.maxErrorOver(t0,t1) is inflated into the NARROW phase
 *    (sphere radius / box extent), not just the broad phase; unknown error => UNSUPPORTED.
 *  - ContactPolicy is honoured on all supported branches (TOUCHING vs PENETRATING).
 *  - Rotation is always UNSUPPORTED.
 */
public final class DynamicCollisionDetector {
    private final ContinuousCollisionDetector ccd;
    private final NumericTolerance tol;

    public DynamicCollisionDetector() { this(new ContinuousCollisionDetector()); }
    public DynamicCollisionDetector(ContinuousCollisionDetector ccd) {
        this.ccd = ccd; this.tol = NumericTolerance.DEFAULT;
    }

    public DynamicSweepResult sweep(Shape3D agent, Transform3D agentStart, Vector3 agentVelocity,
                                    DynamicObstacle obstacle, double t0, double t1, ContactPolicy policy) {
        if (agent == null || agentStart == null || agentVelocity == null || obstacle == null || policy == null) {
            throw new IllegalArgumentException("arguments required");
        }
        if (!(t1 > t0) || !Double.isFinite(t0) || !Double.isFinite(t1)) {
            throw new IllegalArgumentException("t0/t1 must be finite with t1 > t0");
        }
        if (!isFinite(agentVelocity) || !isFinite(agentStart.translation())) {
            return DynamicSweepResult.unsupported("non-finite agent velocity/position");
        }
        if (t0 < obstacle.validFrom() || t1 > obstacle.validTo()) {
            return DynamicSweepResult.unsupported("time range outside prediction window");
        }

        // (1) Motion capability contract - unknown motion is NEVER static.
        MotionSegment seg = obstacle.motionOver(t0, t1);
        if (seg == null || !seg.supported() || !seg.isConstantVelocity()) {
            return DynamicSweepResult.unsupported("obstacle motion model not constant-velocity over interval");
        }
        if (!seg.fixedOrientation()) {
            return DynamicSweepResult.unsupported("rotating obstacle motion not supported");
        }
        // (2) Prediction error must be known and finite; unknown => UNSUPPORTED (not zero).
        double err = obstacle.maxErrorOver(t0, t1);
        if (!Double.isFinite(err) || err < 0) {
            return DynamicSweepResult.unsupported("prediction error bound unknown over interval");
        }
        // (3) Rotation check on agent + obstacle pose.
        if (!agentStart.rotation().approxEquals(Quaternion.IDENTITY, tol)
                || !seg.start().rotation().approxEquals(Quaternion.IDENTITY, tol)) {
            return DynamicSweepResult.unsupported("rotating bodies not supported in dynamic CCD");
        }

        double dt = t1 - t0;
        Vector3 relativeVelocity = agentVelocity.subtract(seg.velocity());
        Vector3 translation = relativeVelocity.scale(dt);

        // (4) Sphere-sphere analytic branch with policy-aware contact semantics + error inflation.
        if (agent instanceof Sphere sa && obstacle.shape() instanceof Sphere sb) {
            return analyticSphereSphere(sa, sb, agentStart.translation(), seg.start().translation(),
                    relativeVelocity, t0, t1, err, policy);
        }
        // (5) Box obstacle: inflate the box AABB by prediction error, narrow phase still CCD.
        if (obstacle.shape() instanceof BoxShape) {
            AABB base = obstacle.shape().worldBounds(seg.start());
            AABB inflated = inflate(base, err);
            SweepResult r = sweepAgainstInflatedAabb(agent, agentStart, translation, inflated, policy);
            return fromStatic(r, t0, dt, policy);
        }
        // (6) Box agent vs Sphere obstacle: use a CONSERVATIVE bounding sphere around the box
        // (encloses the box + its offset from the reference point), then the analytic sphere-sphere
        // branch. This can false-positive but cannot miss; the previous sweepSphereBox role-swap
        // path had a false-negative bug (verified by an independent Box-Sphere reference).
        if (agent instanceof BoxShape && obstacle.shape() instanceof Sphere sb) {
            AABB agentBox = agent.worldBounds(agentStart);
            Vector3 mn = new Vector3(agentBox.minX(), agentBox.minY(), agentBox.minZ());
            Vector3 mx = new Vector3(agentBox.maxX(), agentBox.maxY(), agentBox.maxZ());
            Vector3 centre = mn.add(mx).scale(0.5);
            double rBox = mx.subtract(mn).length() * 0.5;
            Transform3D boxPose = Transform3D.translation(centre);
            return analyticSphereSphere(new Sphere(rBox), sb, centre, seg.start().translation(),
                    relativeVelocity, t0, t1, err, policy);
        }
        // Unsupported geometry: explicit, never a silent "safe".
        return DynamicSweepResult.unsupported("dynamic CCD unsupported for "
                + agent.getClass().getSimpleName() + " vs " + obstacle.shape().getClass().getSimpleName());
    }

    private SweepResult sweepAgainstInflatedAabb(Shape3D agent, Transform3D start, Vector3 translation,
                                                 AABB box, ContactPolicy policy) {
        if (agent instanceof Sphere s) {
            return ccd.sweepSphereBox(s.center(start), s.radius(), translation, box);
        }
        if (agent instanceof BoxShape) {
            return ccd.sweep(agent, start, translation,
                    new BoxShape(box), Transform3D.IDENTITY, policy);
        }
        return SweepResult.unsupported("agent shape unsupported for inflated-AABB branch");
    }

    /** Translate a static SweepResult into a policy-aware dynamic result. */
    private DynamicSweepResult fromStatic(SweepResult r, double t0, double dt, ContactPolicy policy) {
        if (!r.supported()) return DynamicSweepResult.unsupported(r.reason());
        if (!r.hit()) return DynamicSweepResult.noHit();
        if (r.initialOverlap()) return DynamicSweepResult.penetrating(t0);
        double tc = r.tContact();
        if (Double.isNaN(tc)) return DynamicSweepResult.noHit();
        // A finite penetration time means genuine overlap follows -> PENETRATING; NaN penetration
        // means tangency/contact only -> TOUCHING.
        boolean penetrating = !Double.isNaN(r.tPenetration());
        DynamicSweepResult res = penetrating
                ? DynamicSweepResult.penetrating(t0 + tc * dt)
                : DynamicSweepResult.touching(t0 + tc * dt);
        return res;
    }

    /**
     * Independent quadratic: d(t)^2 = R^2. disc>0 -> penetration interval (DEEP inside),
     * disc==0 -> tangency, disc<0 -> no contact. Error inflates R conservatively.
     */
    private DynamicSweepResult analyticSphereSphere(Sphere a, Sphere b, Vector3 pa, Vector3 pb,
                                                    Vector3 vRel, double t0, double t1, double err,
                                                    ContactPolicy policy) {
        Vector3 d = pa.subtract(pb);
        double R = a.radius() + b.radius() + err;  // conservative error inflation
        double c = d.lengthSquared() - R * R;
        double disc = 4 * d.dot(vRel) * d.dot(vRel) - 4 * vRel.lengthSquared() * c;
        if (c < 0) return DynamicSweepResult.penetrating(t0);      // start strictly inside
        if (Math.abs(c) <= 1e-12) {
            // starting exactly on (inflated) boundary: approaching => touching now, receding => no
            return d.dot(vRel) < 0 ? DynamicSweepResult.touching(t0) : DynamicSweepResult.noHit();
        }
        double aq = vRel.lengthSquared();
        if (aq <= 0) return DynamicSweepResult.noHit();
        double bq = 2 * d.dot(vRel);
        disc = bq * bq - 4 * aq * c;
        if (disc < 0) return DynamicSweepResult.noHit();
        if (Math.abs(disc) <= 1e-12 * Math.max(1, bq * bq)) {
            double tau = -bq / (2 * aq);
            return (tau >= 0 && tau <= t1 - t0) ? DynamicSweepResult.touching(t0 + tau)
                                                : DynamicSweepResult.noHit();
        }
        double sq = Math.sqrt(disc);
        double tau1 = (-bq - sq) / (2 * aq);   // enter R
        double tau2 = (-bq + sq) / (2 * aq);   // exit R
        double T = t1 - t0;
        if (tau1 > T || tau2 < 0) return DynamicSweepResult.noHit();
        // Penetration region is (tau1, tau2). It counts as PENETRATING only if a positive-length
        // portion lies inside the window; if tau1 is exactly at the window end (or before 0 and
        // we are leaving), the window only touches/overlaps at a boundary -> TOUCHING.
        double enter = Math.max(0.0, tau1);
        double exit = Math.min(T, tau2);
        if (exit - enter > 1e-9) return DynamicSweepResult.penetrating(t0 + enter);
        return DynamicSweepResult.touching(t0 + Math.max(0.0, Math.min(T, tau1)));
    }

    /**
     * PHASE-11: conservative CCD for a CONSTANT_ACCELERATION agent vs a constant-velocity obstacle.
     *
     * The interval [t0,t1] is split into N sub-intervals. On each sub-interval the true quadratic
     * trajectory deviates from the chord (endpoint line) by at most
     *     delta_max = |a_rel| * h^2 / 8,  h = sub-interval duration.
     * We inflate the narrow-phase collision geometry by delta_max, so the constant-velocity sweep
     * of the chord is conservative: it cannot miss a contact of the true accelerated motion.
     * Prediction error (from the obstacle) is added separately on top.
     */
    public DynamicSweepResult sweepAccelerating(Shape3D agent, Transform3D agentStart, Vector3 agentVelocity,
                                                 Vector3 agentAccel, DynamicObstacle obstacle,
                                                 double t0, double t1, int subIntervals, ContactPolicy policy) {
        if (agent == null || agentStart == null || agentVelocity == null || agentAccel == null
                || obstacle == null || policy == null) throw new IllegalArgumentException("arguments required");
        if (!(t1 > t0) || !isFinite(agentVelocity) || !isFinite(agentAccel)) {
            throw new IllegalArgumentException("invalid time/velocity/acceleration");
        }
        if (subIntervals < 1) throw new IllegalArgumentException("subIntervals must be >= 1");
        if (t0 < obstacle.validFrom() || t1 > obstacle.validTo())
            return DynamicSweepResult.unsupported("time range outside prediction window");
        MotionSegment seg = obstacle.motionOver(t0, t1);
        if (seg == null || !seg.supported() || !seg.isConstantVelocity())
            return DynamicSweepResult.unsupported("obstacle motion not constant-velocity");
        double err = obstacle.maxErrorOver(t0, t1);
        if (!Double.isFinite(err) || err < 0)
            return DynamicSweepResult.unsupported("prediction error unknown");
        if (!agentStart.rotation().approxEquals(Quaternion.IDENTITY, tol)
                || !seg.start().rotation().approxEquals(Quaternion.IDENTITY, tol))
            return DynamicSweepResult.unsupported("rotating bodies not supported");
        Vector3 aRel = agentAccel;                 // obstacle has zero acceleration
        double h = (t1 - t0) / subIntervals;
        double delta = aRel.length() * h * h / 8.0; // motion-approximation error bound
        double totalInflation = err + delta;        // prediction error + approximation error

        Vector3 p = agentStart.translation();
        Vector3 v = agentVelocity;
        for (int k = 0; k < subIntervals; k++) {
            double s0 = t0 + k * h, s1 = s0 + h;
            // chord endpoint velocity: average velocity over the sub-interval (exact for quadratic)
            Vector3 vChord = v.add(aRel.scale(h / 2.0));
            // conservative obstacle wrapper that adds delta inflation to its error bound
            DynamicObstacle inflated = inflatingWrapper(obstacle, totalInflation - err);
            DynamicSweepResult r = sweep(agent, Transform3D.translation(p), vChord, inflated, s0, s1, policy);
            if (!r.supported()) return r;
            if (r.collides(policy)) return r;
            // advance exact quadratic state to sub-interval end
            p = p.add(v.scale(h)).add(aRel.scale(0.5 * h * h));
            v = v.add(aRel.scale(h));
        }
        return DynamicSweepResult.noHit();
    }

    /** Wrap an obstacle adding extra error inflation (delta) on top of its own prediction error. */
    private DynamicObstacle inflatingWrapper(DynamicObstacle base, double extra) {
        return new DynamicObstacle() {
            public long id() { return base.id(); }
            public Shape3D shape() { return base.shape(); }
            public Transform3D transformAt(double t) { return base.transformAt(t); }
            public io.geopath3d.geometry.AABB boundsOver(double a, double b) {
                io.geopath3d.geometry.AABB q = base.boundsOver(a, b);
                return new io.geopath3d.geometry.AABB(
                        new Vector3(q.minX()-extra, q.minY()-extra, q.minZ()-extra),
                        new Vector3(q.maxX()+extra, q.maxY()+extra, q.maxZ()+extra));
            }
            public double validFrom() { return base.validFrom(); }
            public double validTo() { return base.validTo(); }
            public double errorAt(double t) { return base.errorAt(t); }
            public MotionSegment motionOver(double a, double b) { return base.motionOver(a, b); }
            public double maxErrorOver(double a, double b) {
                double e = base.maxErrorOver(a, b);
                return Double.isFinite(e) ? e + extra : Double.NaN;
            }
        };
    }

    /** Flip a Box-vs-Sphere dynamic result obtained by role swap back to agent-centric semantics. */
    private DynamicSweepResult flipDynamic(DynamicSweepResult r) {
        if (!r.supported() || r.kind() == DynamicSweepResult.ContactKind.NO_CONTACT) return r;
        return switch (r.kind()) {
            case PENETRATING -> DynamicSweepResult.penetrating(r.time());
            case TOUCHING -> DynamicSweepResult.touching(r.time());
            default -> r;
        };
    }

    private static AABB inflate(AABB b, double e) {
        return new AABB(
                new Vector3(b.minX() - e, b.minY() - e, b.minZ() - e),
                new Vector3(b.maxX() + e, b.maxY() + e, b.maxZ() + e));
    }
    private static boolean isFinite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }
}
