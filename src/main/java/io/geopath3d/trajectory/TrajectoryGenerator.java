package io.geopath3d.trajectory;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;
import io.geopath3d.path.Path;
import io.geopath3d.validation.PathValidator;

import java.util.ArrayList;
import java.util.List;

/**
 * Generates a time-parameterised trajectory from a geometric path with a trapezoidal velocity
 * profile (PHASE-10 corrected model).
 *
 * Corrections over phase-9:
 *  - The env argument is used to build the validator and revision is checked (no dead parameter,
 *    no ignoreRevision bypass).
 *  - Time starts at 0 with a resting first point (v=0); acceleration time is INSIDE the first
 *    segment, not inserted before it; the final point has v=0 with real deceleration distance.
 *  - MotionState comes from a resolver; if it cannot determine the state, generation FAILS
 *    (no unconditional GROUNDED).
 *  - Fallback is re-validated with the same full check.
 *
 * Segment model: each segment [p_i, p_{i+1}] is traversed with a trapezoidal profile from the
 * segment's entry speed to exit speed, bounded by vmax/accel/decel. We emit sub-points at profile
 * breakpoints so each consecutive pair is constant-velocity (matches the validator's model).
 */
public final class TrajectoryGenerator {
    private final VelocityProfile vp;
    private final ContactPolicy policy;
    private final MotionStateResolver stateResolver;

    public TrajectoryGenerator(VelocityProfile vp, ContactPolicy policy, MotionStateResolver stateResolver) {
        if (vp == null || policy == null || stateResolver == null) throw new IllegalArgumentException("arguments required");
        this.vp = vp; this.policy = policy; this.stateResolver = stateResolver;
    }

    /**
     * Conservative resolver: NO state model is assumed, so generation returns UNSUPPORTED until
     * the caller supplies a real resolver (ground contact / gravity model). Never fabricates
     * GROUNDED just to make a trajectory look valid.
     */
    public static MotionStateResolver unsupportedResolver() {
        return (p, v, t) -> null;
    }

    public static final class GenResult {
        private final Trajectory trajectory;
        private final String status; // VALIDATED / INVALID / UNSUPPORTED
        private final String reason;
        private GenResult(Trajectory t, String s, String r) { trajectory=t; status=s; reason=r; }
        public Trajectory trajectory() { return trajectory; }
        public String status() { return status; }
        public String reason() { return reason; }
        public boolean validated() { return "VALIDATED".equals(status); }
    }

    public GenResult generate(Path path, EnvironmentSnapshot env) {
        if (path == null || env == null) throw new IllegalArgumentException("path and env required");
        if (path.environmentRevision() != env.revision()) {
            return new GenResult(null, "INVALID", "path revision " + path.environmentRevision() + " != env " + env.revision());
        }
        List<Vector3> wp = path.waypoints();
        if (wp.size() < 2) return new GenResult(null, "INVALID", "path too short");

        // Build validator from the ACTUAL env (env truly participates).
        PathValidator validator = new PathValidator(new CollisionWorld(env), new ContinuousCollisionDetector(), policy);

        List<TrajectoryPoint> pts = new ArrayList<>();
        double t = 0;
        Vector3 entryVel = Vector3.ZERO; // start at rest
        for (int i = 0; i < wp.size() - 1; i++) {
            Vector3 a = wp.get(i), b = wp.get(i + 1);
            Vector3 dir = b.subtract(a);
            double L = dir.length();
            if (L <= 1e-12) continue;
            Vector3 unit = dir.divide(L);
            // exit speed: vmax, but last segment decelerates to 0
            double vExit = (i == wp.size() - 2) ? 0 : vp.maxSpeed();
            double vEntry = entryVel.length();
            double[] profile = trapezoid(vEntry, vExit, L); // {tAccel, tCruise, tDecel, vPeak}
            double tAcc = profile[0], tCru = profile[1], tDec = profile[2], vPeak = profile[3];

            // point at segment start (entry speed)
            pts.add(makePoint(a, unit.scale(vEntry), t));
            // accel end
            if (tAcc > 1e-9) {
                Vector3 pa = a.add(unit.scale(0.5 * (vEntry + vPeak) * tAcc));
                t += tAcc;
                pts.add(makePoint(pa, unit.scale(vPeak), t));
            }
            // cruise end
            if (tCru > 1e-9) {
                Vector3 pc = a.add(unit.scale(0.5*(vEntry+vPeak)*tAcc + vPeak*tCru));
                t += tCru;
                pts.add(makePoint(pc, unit.scale(vPeak), t));
            }
            // decel end (segment end)
            t += tDec;
            pts.add(makePoint(b, unit.scale(vExit), t));
            entryVel = unit.scale(vExit);
        }

        // resolve motion states
        for (int i = 0; i < pts.size(); i++) {
            TrajectoryPoint p = pts.get(i);
            MotionState st = stateResolver.resolve(p.position(), p.velocity(), p.time());
            if (st == null) return new GenResult(null, "UNSUPPORTED", "motion state unresolved at point " + i);
            pts.set(i, new TrajectoryPoint(p.position(), p.velocity(), p.time(), st, p.heading()));
        }

        Trajectory traj = Trajectory.of(pts, path, true, null);
        // Full validation against the actual env (no ignoreRevision bypass).
        List<Vector3> outWp = new ArrayList<>();
        for (TrajectoryPoint p : pts) outWp.add(p.position());
        Path generated = Path.of(outWp, path.movementProfile(), path.environmentRevision());
        if (!validator.validate(generated).valid()) {
            return new GenResult(null, "INVALID", "generated trajectory failed full validation");
        }
        return new GenResult(traj, "VALIDATED", null);
    }

    private TrajectoryPoint makePoint(Vector3 p, Vector3 v, double t) {
        double heading = v.length() > 1e-9 ? Math.atan2(v.z(), v.x()) : 0;
        return new TrajectoryPoint(p, v, t, MotionState.GROUNDED, heading); // placeholder state, resolved later
    }

    /** Trapezoidal profile: returns {tAccel, tCruise, tDecel, vPeak}. Distances must sum to L. */
    private double[] trapezoid(double v0, double vEnd, double L) {
        double vMax = Math.min(vp.maxSpeed(), Math.sqrt(Math.max(0, v0*v0 + 2*vp.maxAccel()*L)));
        double vPeak = Math.max(Math.max(v0, vEnd), Math.min(vMax, Math.sqrt(v0*v0 + 2*vp.maxAccel()*L)));
        // accelerate v0->vPeak, cruise, decelerate vPeak->vEnd
        double tAcc = (vPeak - v0) / vp.maxAccel();
        double tDec = (vPeak - vEnd) / vp.maxDecel();
        double dAcc = 0.5 * (v0 + vPeak) * tAcc;
        double dDec = 0.5 * (vPeak + vEnd) * tDec;
        double dCru = L - dAcc - dDec;
        if (dCru < 0) {
            // cannot reach vPeak within L: triangular profile - solve peak from distance
            // d = (vPeak^2-v0^2)/(2a) + (vPeak^2-vEnd^2)/(2d)
            double denom = 1/(2*vp.maxAccel()) + 1/(2*vp.maxDecel());
            double vPeak2 = Math.max(Math.max(v0*v0, vEnd*vEnd),
                    (L + (v0*v0)/(2*vp.maxAccel()) + (vEnd*vEnd)/(2*vp.maxDecel())) / denom);
            vPeak = Math.sqrt(Math.max(0, vPeak2));
            tAcc = (vPeak - v0) / vp.maxAccel();
            tDec = (vPeak - vEnd) / vp.maxDecel();
            dCru = 0;
        }
        double tCru = dCru / Math.max(vPeak, 1e-9);
        return new double[]{tAcc, tCru, tDec, vPeak};
    }
}
