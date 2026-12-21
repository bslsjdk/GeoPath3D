package io.geopath3d.collision;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * Continuous collision detection for two bodies in relative motion (PHASE-9).
 *
 * For constant-velocity, fixed-orientation bodies on [t0,t1]:
 *   A(t) = posA0 + vA*(t-t0),  B(t) = posB0 + vB*(t-t0)
 * Relative frame: B static, A moves with v_rel = vA - vB. This is EXACT for linear motion and
 * reuses the existing static CCD (no second collision system).
 *
 * Sphere-sphere uses an independent analytic quadratic (used as a reference, not self-proof).
 * Rotation of either body is explicitly UNSUPPORTED (see phase-5) and never returned as safe.
 */
public final class DynamicCollisionDetector {
    private final ContinuousCollisionDetector ccd;
    private final NumericTolerance tol;

    public DynamicCollisionDetector() { this(new ContinuousCollisionDetector()); }
    public DynamicCollisionDetector(ContinuousCollisionDetector ccd) {
        this.ccd = ccd; this.tol = NumericTolerance.DEFAULT;
    }

    /**
     * Sweep a moving body against a dynamic obstacle over absolute time [t0,t1].
     * agentStart is the agent transform at t0; agentVelocity is its constant linear velocity.
     */
    public DynamicSweepResult sweep(Shape3D agent, Transform3D agentStart, Vector3 agentVelocity,
                                    DynamicObstacle obstacle, double t0, double t1, ContactPolicy policy) {
        if (agent == null || agentStart == null || agentVelocity == null || obstacle == null) {
            throw new IllegalArgumentException("arguments required");
        }
        if (!(t1 > t0)) throw new IllegalArgumentException("t1 must exceed t0");
        if (t0 < obstacle.validFrom() || t1 > obstacle.validTo()) {
            return DynamicSweepResult.unsupported("time range outside prediction window");
        }
        // Rotation check: both agent transform and obstacle transform must be identity rotation.
        // (ConstantVelocityObstacle never rotates; agentStart may.)
        if (!agentStart.rotation().approxEquals(io.geopath3d.math.Quaternion.IDENTITY, tol)
                || !obstacle.transformAt(t0).rotation().approxEquals(io.geopath3d.math.Quaternion.IDENTITY, tol)) {
            return DynamicSweepResult.unsupported("rotating bodies not supported in dynamic CCD");
        }
        double dt = t1 - t0;
        // Dynamic obstacles carry a velocity; unknown implementations are treated as static
        // (conservative only if they truly are static - otherwise caller must use a known type).
        Vector3 obsVel = obstacle instanceof io.geopath3d.dynamic.ConstantVelocityObstacle cvo
                ? cvo.velocity() : Vector3.ZERO;
        Vector3 relativeVelocity = agentVelocity.subtract(obsVel);
        Vector3 translation = relativeVelocity.scale(dt);

        // Sphere-sphere analytic reference path
        if (agent instanceof Sphere sa && obstacle.shape() instanceof Sphere sb) {
            return analyticSphereSphere(sa, sb, agentStart.translation(), obstacle.transformAt(t0).translation(),
                    relativeVelocity, t0, t1);
        }
        SweepResult r = ccd.sweep(agent, agentStart, translation, obstacle.shape(), obstacle.transformAt(t0), policy);
        if (!r.supported()) return DynamicSweepResult.unsupported(r.reason());
        if (!r.hit()) return DynamicSweepResult.noHit();
        if (r.initialOverlap()) return DynamicSweepResult.hit(t0);
        double tc = r.tContact();
        if (Double.isNaN(tc)) return DynamicSweepResult.noHit();
        return DynamicSweepResult.hit(t0 + tc * dt);
    }

    /** Independent quadratic solution for two spheres with constant relative velocity. */
    private DynamicSweepResult analyticSphereSphere(Sphere a, Sphere b, Vector3 pa, Vector3 pb,
                                                    Vector3 vRel, double t0, double t1) {
        Vector3 d = pa.subtract(pb);
        double R = a.radius() + b.radius();
        double c = d.lengthSquared() - R * R;
        if (c <= 0) return DynamicSweepResult.hit(t0); // initial overlap/touch
        double bq = 2 * d.dot(vRel);
        double aq = vRel.lengthSquared();
        if (aq <= 0) return DynamicSweepResult.noHit();
        double disc = bq * bq - 4 * aq * c;
        if (disc < 0) return DynamicSweepResult.noHit();
        double sq = Math.sqrt(disc);
        double tau = (-bq - sq) / (2 * aq);
        if (tau < 0 || tau > t1 - t0) return DynamicSweepResult.noHit();
        return DynamicSweepResult.hit(t0 + tau);
    }
}
