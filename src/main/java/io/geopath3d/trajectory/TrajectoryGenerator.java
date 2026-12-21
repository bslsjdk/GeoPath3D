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
 * Generates a trajectory as EXPLICIT motion segments (PHASE-11). Generator, validator and CCD
 * share TrajectorySegment as the single source of truth for motion between points.
 *
 * Model: each path segment is traversed independently from rest to rest (conservative corner
 * handling - no instantaneous direction change; direction changes only at v=0). Within a segment
 * a trapezoidal/triangular velocity profile is emitted as CONSTANT_ACCELERATION +
 * CONSTANT_VELOCITY + CONSTANT_ACCELERATION segments with explicit time bounds on the absolute
 * time axis (startTime is caller-supplied).
 */
public final class TrajectoryGenerator {
    private final VelocityProfile vp;
    private final ContactPolicy policy;
    private final MotionStateResolver stateResolver;

    public TrajectoryGenerator(VelocityProfile vp, ContactPolicy policy, MotionStateResolver stateResolver) {
        if (vp == null || policy == null || stateResolver == null) throw new IllegalArgumentException("arguments required");
        this.vp = vp; this.policy = policy; this.stateResolver = stateResolver;
    }

    public static MotionStateResolver unsupportedResolver() { return (p, v, t) -> null; }

    public static final class GenResult {
        private final Trajectory trajectory;
        private final String status; // GENERATED / INVALID / UNSUPPORTED
        private final String reason;
        private GenResult(Trajectory t, String s, String r) { trajectory=t; status=s; reason=r; }
        public Trajectory trajectory() { return trajectory; }
        public String status() { return status; }
        public String reason() { return reason; }
    }

    public GenResult generate(Path path, EnvironmentSnapshot env) { return generate(path, env, 0.0); }

    public GenResult generate(Path path, EnvironmentSnapshot env, double startTime) {
        if (path == null || env == null || !Double.isFinite(startTime)) throw new IllegalArgumentException("path/env/startTime required");
        if (path.environmentRevision() != env.revision()) {
            return new GenResult(null, "INVALID", "path revision " + path.environmentRevision() + " != env " + env.revision());
        }
        List<Vector3> wp = path.waypoints();
        if (wp.size() < 2) return new GenResult(null, "INVALID", "path too short");

        List<TrajectorySegment> segs = new ArrayList<>();
        double t = startTime;
        for (int i = 0; i < wp.size() - 1; i++) {
            Vector3 a = wp.get(i), b = wp.get(i + 1);
            Vector3 dir = b.subtract(a);
            double L = dir.length();
            if (L <= 1e-12) continue; // no instant jump / no duplicate timestamp
            Vector3 unit = dir.divide(L);
            // feasibility: triangular peak from v0=vEnd=0
            double vPeak2 = L / (1/(2*vp.maxAccel()) + 1/(2*vp.maxDecel()));
            double vPeak = Math.sqrt(Math.max(0, vPeak2));
            if (vPeak > vp.maxSpeed()) vPeak = vp.maxSpeed(); // trapezoid with cruise
            double tAcc = vPeak / vp.maxAccel();
            double dAcc = 0.5 * vPeak * tAcc;
            double tDec = vPeak / vp.maxDecel();
            double dDec = 0.5 * vPeak * tDec;
            double dCru = L - dAcc - dDec;
            if (dCru < -1e-9) return new GenResult(null, "INVALID", "segment " + i + " velocity profile infeasible");
            dCru = Math.max(0, dCru);
            double tCru = dCru / Math.max(vPeak, 1e-9);

            // accel 0 -> vPeak
            if (tAcc > 1e-9) {
                segs.add(TrajectorySegment.constantAcceleration(a, Vector3.ZERO, unit.scale(vp.maxAccel()), t, tAcc));
                t += tAcc;
            }
            Vector3 pCru = a.add(unit.scale(dAcc));
            // cruise
            if (tCru > 1e-9) {
                segs.add(TrajectorySegment.constantVelocity(pCru, unit.scale(vPeak), t, tCru));
                t += tCru;
            }
            // decel vPeak -> 0
            Vector3 pDec = pCru.add(unit.scale(dCru));
            if (tDec > 1e-9) {
                segs.add(TrajectorySegment.constantAcceleration(pDec, unit.scale(vPeak),
                        unit.scale(-vp.maxDecel()), t, tDec));
                t += tDec;
            }
            // verify segment end matches b (numerical)
            Vector3 end = segs.get(segs.size()-1).p1();
            if (end.subtract(b).length() > 1e-6) {
                return new GenResult(null, "INVALID", "segment " + i + " endpoint mismatch");
            }
        }

        // motion states via resolver (explicit, may reject)
        for (TrajectorySegment s : segs) {
            MotionState st = stateResolver.resolve(s.p0(), s.v0(), s.t0());
            if (st == null) return new GenResult(null, "UNSUPPORTED", "motion state unresolved at t=" + s.t0());
        }

        // Persist resolver results for every segment start + final endpoint (phase-12 defect 5).
        java.util.List<MotionState> states = new java.util.ArrayList<>();
        for (TrajectorySegment s : segs) {
            MotionState st = stateResolver.resolve(s.p0(), s.v0(), s.t0());
            if (st == null) return new GenResult(null, "UNSUPPORTED", "motion state unresolved at t=" + s.t0());
            states.add(st);
        }
        if (!segs.isEmpty()) {
            TrajectorySegment last = segs.get(segs.size()-1);
            MotionState st = stateResolver.resolve(last.p1(), last.v1(), last.t1());
            if (st == null) return new GenResult(null, "UNSUPPORTED", "motion state unresolved at endpoint");
            states.add(st);
        }
        Trajectory traj = Trajectory.ofSegments(segs, path, false, null, states);
        // Independent static validation on the REAL trajectory geometry (not just sourcePath).
        PathValidator validator = new PathValidator(new CollisionWorld(env), new ContinuousCollisionDetector(), policy);
        List<Vector3> realWp = new ArrayList<>();
        for (TrajectorySegment s : segs) realWp.add(s.p0());
        if (!segs.isEmpty()) realWp.add(segs.get(segs.size()-1).p1());
        Path real = Path.of(realWp, path.movementProfile(), path.environmentRevision());
        if (!validator.validate(real).valid()) {
            return new GenResult(null, "INVALID", "generated trajectory failed static validation");
        }
        return new GenResult(traj, "GENERATED", null);
    }
}
