package io.geopath3d.trajectory;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Independent validator for a time-parameterised trajectory (PHASE-9). Verifies the trajectory's
 * own kinematic constraints and checks it against dynamic obstacles along every SEGMENT (not just
 * at sample points) using the dynamic CCD. Rotation is unsupported and rejected explicitly.
 */
public final class TrajectoryValidator {
    private final VelocityProfile vp;
    private final DynamicCollisionDetector dynamicCcd;

    public TrajectoryValidator(VelocityProfile vp) {
        if (vp == null) throw new IllegalArgumentException("velocity profile required");
        this.vp = vp; this.dynamicCcd = new DynamicCollisionDetector();
    }

    public static final class Validation {
        private final boolean valid;
        private final String reason;
        private Validation(boolean v, String r) { valid = v; reason = r; }
        public boolean valid() { return valid; }
        public String reason() { return reason; }
    }

    /** Validate kinematics + dynamic collisions over [t0,t1]. */
    public Validation validate(Trajectory traj, List<DynamicObstacle> obstacles, double t0, double t1) {
        List<TrajectoryPoint> pts = traj.points();
        if (pts.size() < 2) return new Validation(false, "too few trajectory points");
        double prevT = pts.get(0).time();
        for (int i = 1; i < pts.size(); i++) {
            TrajectoryPoint p = pts.get(i);
            if (!(p.time() > prevT)) return new Validation(false, "time not strictly increasing at " + i);
            if (p.velocity().length() > vp.maxSpeed() + 1e-9) return new Validation(false, "speed exceeds vmax at " + i);
            prevT = p.time();
        }
        // segment-wise dynamic collision: treat each segment as constant-velocity agent motion
        for (int i = 1; i < pts.size(); i++) {
            TrajectoryPoint a = pts.get(i - 1), b = pts.get(i);
            double segT = b.time() - a.time();
            Vector3 segVel = b.position().subtract(a.position()).scale(1.0 / segT);
            // use agent bounding sphere for a conservative broad-phase CCD check
            double agentR = 0.3;
            Sphere agent = new Sphere(agentR);
            for (DynamicObstacle obs : obstacles) {
                if (segT <= 0) continue;
                double s0 = a.time(), s1 = b.time();
                if (s0 < obs.validFrom() || s1 > obs.validTo())
                    return new Validation(false, "trajectory segment outside obstacle prediction window");
                DynamicSweepResult r = dynamicCcd.sweep(agent, io.geopath3d.math.Transform3D.translation(a.position()),
                        segVel, obs, s0, s1, ContactPolicy.TOUCHING_IS_COLLISION);
                if (!r.supported()) return new Validation(false, "unsupported dynamic sweep: " + r.reason());
                if (r.hit()) return new Validation(false, "dynamic collision at t=" + r.time() + " segment " + i);
            }
        }
        return new Validation(true, null);
    }
}
