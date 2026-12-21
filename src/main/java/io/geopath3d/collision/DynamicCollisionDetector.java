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
        // (6) Box agent vs Sphere obstacle: reuse static sphere-box sweep with relative motion,
        // inflating the sphere radius by prediction error. Conservative and exact for translation.
        if (agent instanceof BoxShape && obstacle.shape() instanceof Sphere sb) {
            AABB agentBox = agent.worldBounds(agentStart);
            SweepResult r = ccd.sweepSphereBox(sb.center(seg.start()), sb.radius() + err,
                    translation.negate(), agentBox);
            return flipDynamic(fromStatic(r, t0, dt, policy));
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
