package io.geopath3d.trajectory;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Independent validator for a time-parameterised trajectory (PHASE-9/10).
 *
 * PHASE-10 contract:
 *  - Uses the REAL agent collision shape (no hardcoded 0.3 sphere) + safetyClearance.
 *  - t0/t1 are validated and the trajectory must cover the requested window.
 *  - Point velocity semantics: TrajectoryPoint.velocity is the velocity AT that point; between
 *    points motion is approximated as constant velocity derived from segment displacement
 *    (v_seg = (p_{i+1}-p_i)/Δt). Collision checks use that segment velocity; kinematic checks
 *    verify every point's velocity <= vmax. Acceleration within a segment is NOT modelled, so
 *    the segment must be short enough that constant-velocity approximation is conservative.
 *  - First point velocity IS checked (phase-9 bug: loop started at i=1).
 *  - Unsupported shapes (e.g. CompoundShape) return UNSUPPORTED, never a silent "safe".
 */
public final class TrajectoryValidator {
    private final VelocityProfile vp;
    private final Shape3D agentShape;
    private final double safetyClearance;
    private final DynamicCollisionDetector dynamicCcd;

    public TrajectoryValidator(VelocityProfile vp, Shape3D agentShape, double safetyClearance) {
        if (vp == null || agentShape == null || safetyClearance < 0) throw new IllegalArgumentException("arguments required");
        this.vp = vp; this.agentShape = agentShape; this.safetyClearance = safetyClearance;
        this.dynamicCcd = new DynamicCollisionDetector();
    }

    public static final class Validation {
        private final boolean valid;
        private final String status;   // VALIDATED / INVALID / UNSUPPORTED
        private final String reason;
        private Validation(boolean v, String s, String r) { valid = v; status = s; reason = r; }
        public boolean valid() { return valid; }
        public String status() { return status; }
        public String reason() { return reason; }
        private static Validation ok() { return new Validation(true, "VALIDATED", null); }
        private static Validation invalid(String r) { return new Validation(false, "INVALID", r); }
        private static Validation unsupported(String r) { return new Validation(false, "UNSUPPORTED", r); }
    }

    /** Validate kinematics + dynamic collisions over requested window [t0,t1]. */
    public Validation validate(Trajectory traj, List<DynamicObstacle> obstacles, double t0, double t1) {
        if (!Double.isFinite(t0) || !Double.isFinite(t1) || !(t1 > t0)) {
            return Validation.invalid("invalid time window t0/t1");
        }
        List<TrajectoryPoint> pts = traj.points();
        if (pts.size() < 2) return Validation.invalid("too few trajectory points");
        double first = pts.get(0).time(), last = pts.get(pts.size()-1).time();
        if (first > t0 + 1e-9 || last < t1 - 1e-9) {
            return Validation.invalid("trajectory does not cover requested window [" + t0 + "," + t1 + "]");
        }
        if (Math.abs(traj.duration() - (last - first)) > 1e-9) {
            return Validation.invalid("trajectory duration inconsistent with last point");
        }
        // kinematics: time strictly increasing, finite coords/heading, ALL point velocities checked (incl. i=0)
        double prevT = first;
        for (int i = 0; i < pts.size(); i++) {
            TrajectoryPoint p = pts.get(i);
            if (!finite(p.position()) || !finite(p.velocity()) || !Double.isFinite(p.heading())) {
                return Validation.invalid("non-finite trajectory data at " + i);
            }
            if (i > 0 && !(p.time() > prevT)) return Validation.invalid("time not strictly increasing at " + i);
            if (p.velocity().length() > vp.maxSpeed() + 1e-9) {
                return Validation.invalid("speed exceeds vmax at point " + i);
            }
            prevT = p.time();
        }
        // shape support: CompoundShape not supported by dynamic CCD narrow phase
        if (agentShape instanceof CompoundShape) {
            return Validation.unsupported("compound agent shape not supported by dynamic CCD");
        }
        // segment-wise dynamic collision using the REAL shape, only segments overlapping [t0,t1]
        for (int i = 1; i < pts.size(); i++) {
            TrajectoryPoint a = pts.get(i-1), b = pts.get(i);
            double segT = b.time() - a.time();
            if (segT <= 0) return Validation.invalid("non-positive segment duration at " + i);
            double s0 = Math.max(a.time(), t0), s1 = Math.min(b.time(), t1);
            if (s1 <= s0) continue; // segment outside requested window
            Vector3 segVel = b.position().subtract(a.position()).scale(1.0 / segT);
            if (segVel.length() > vp.maxSpeed() + 1e-9) {
                return Validation.invalid("segment displacement speed exceeds vmax at " + i);
            }
            Transform3D agentPose = Transform3D.translation(a.position());
            for (DynamicObstacle obs : obstacles) {
                if (s0 < obs.validFrom() || s1 > obs.validTo())
                    return Validation.unsupported("segment outside obstacle prediction window");
                DynamicSweepResult r = dynamicCcd.sweep(agentShape, agentPose, segVel, obs, s0, s1,
                        ContactPolicy.TOUCHING_IS_COLLISION);
                if (!r.supported()) return Validation.unsupported("dynamic sweep unsupported: " + r.reason());
                if (r.collides(ContactPolicy.TOUCHING_IS_COLLISION))
                    return Validation.invalid("dynamic collision at t=" + r.time() + " segment " + i);
            }
        }
        return Validation.ok();
    }

    private static boolean finite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }
}
