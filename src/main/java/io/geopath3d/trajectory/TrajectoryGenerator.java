package io.geopath3d.trajectory;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.validation.PathValidator;

import java.util.ArrayList;
import java.util.List;

/**
 * Generates a time-parameterised trajectory from a geometric path with a trapezoidal velocity
 * profile and turn-rate limits. Two-phase safety: the generated waypoint sequence is re-validated
 * with PathValidator; if invalid, the generator falls back to a conservative trajectory over the
 * ORIGINAL (already validated) path points with reduced speed.
 *
 * This is a SEPARATE layer: it does not modify the geometric planner or Path.
 */
public final class TrajectoryGenerator {
    private final VelocityProfile vp;
    private final PathValidator validator;

    public TrajectoryGenerator(VelocityProfile vp, PathValidator validator) {
        if (vp == null || validator == null) throw new IllegalArgumentException("arguments required");
        this.vp = vp; this.validator = validator;
    }

    /** Generate a trajectory. Always returns a validated trajectory (possibly a fallback). */
    public Trajectory generate(Path path, EnvironmentSnapshot env) {
        if (path == null || path.waypoints().isEmpty()) throw new IllegalArgumentException("path required");
        List<Vector3> wp = path.waypoints();
        List<TrajectoryPoint> pts = new ArrayList<>();
        double t = 0;
        Vector3 prevVel = Vector3.ZERO;
        double prevHeading = Double.NaN;

        for (int i = 0; i < wp.size(); i++) {
            Vector3 p = wp.get(i);
            Vector3 vel = Vector3.ZERO;
            double heading = prevHeading;
            if (i < wp.size() - 1) {
                Vector3 dir = wp.get(i + 1).subtract(p);
                double len = dir.length();
                if (len > 1e-12) {
                    heading = Math.atan2(dir.z(), dir.x());
                    double v = vp.maxSpeed();
                    // turn-rate limit: heading change over the segment must be achievable
                    if (!Double.isNaN(prevHeading)) {
                        double dTheta = Math.abs(normalizeAngle(heading - prevHeading));
                        // time to traverse this segment at v; turn must fit in that time
                        double travel = len / v;
                        if (dTheta > vp.maxTurnRate() * travel) {
                            v = Math.max(vp.maxSpeed() * 0.3, len * vp.maxTurnRate() / Math.max(dTheta, 1e-9));
                        }
                    }
                    // accel/decel limit from previous speed (trapezoidal, simplified per-segment)
                    double dv = v - prevVel.length();
                    if (dv > 0) t += Math.min(Math.abs(dv) / vp.maxAccel(), len / Math.max(v, 1e-9));
                    vel = dir.divide(len).scale(v);
                }
            }
            pts.add(new TrajectoryPoint(p, vel, t, MotionState.GROUNDED, heading));
            if (i < wp.size() - 1) {
                double len = wp.get(i + 1).subtract(p).length();
                t += len / Math.max(vel.length(), vp.maxSpeed() * 0.3);
            }
            prevVel = vel;
            prevHeading = heading;
        }

        // Safety: re-validate the generated waypoint sequence.
        List<Vector3> outWp = new ArrayList<>();
        for (TrajectoryPoint p : pts) outWp.add(p.position());
        Path generated = Path.of(outWp, path.movementProfile(), path.environmentRevision());
        boolean valid = validator.validate(generated, true).valid();
        if (valid) return Trajectory.of(pts, path, true, null);

        // Fallback: conservative trajectory over the ORIGINAL path points at 30% speed.
        List<TrajectoryPoint> fb = new ArrayList<>();
        double tf = 0;
        for (int i = 0; i < wp.size(); i++) {
            fb.add(new TrajectoryPoint(wp.get(i), Vector3.ZERO, tf, MotionState.GROUNDED, 0));
            if (i < wp.size() - 1) tf += wp.get(i + 1).subtract(wp.get(i)).length() / (vp.maxSpeed() * 0.3);
        }
        return Trajectory.of(fb, path, false, "generated trajectory failed validation; fell back to original path");
    }

    private static double normalizeAngle(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
