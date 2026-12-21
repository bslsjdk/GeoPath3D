package io.geopath3d.trajectory;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * PHASE-11 validator: interprets a trajectory via its EXPLICIT motion segments (same model as the
 * generator and CCD). Time-window cropping uses true interpolation p(s0)/v(s0); constant-accel
 * segments use conservative sub-interval CCD; safetyClearance inflates the narrow-phase shape.
 */
public final class TrajectoryValidator {
    private final VelocityProfile vp;
    private final Shape3D agentShape;
    private final double safetyClearance;
    private final DynamicCollisionDetector dynamicCcd;

    public TrajectoryValidator(VelocityProfile vp, Shape3D agentShape, double safetyClearance) {
        if (vp == null || agentShape == null || !Double.isFinite(safetyClearance) || safetyClearance < 0)
            throw new IllegalArgumentException("arguments required / clearance must be >=0 finite");
        this.vp = vp; this.agentShape = agentShape; this.safetyClearance = safetyClearance;
        this.dynamicCcd = new DynamicCollisionDetector();
    }

    public static final class Validation {
        private final boolean valid;
        private final String status;
        private final String reason;
        private Validation(boolean v, String s, String r) { valid=v; status=s; reason=r; }
        public boolean valid() { return valid; }
        public String status() { return status; }
        public String reason() { return reason; }
        static Validation ok() { return new Validation(true,"VALIDATED",null); }
        static Validation invalid(String r) { return new Validation(false,"INVALID",r); }
        static Validation unsupported(String r) { return new Validation(false,"UNSUPPORTED",r); }
    }

    public Validation validate(Trajectory traj, List<DynamicObstacle> obstacles, double t0, double t1) {
        if (!Double.isFinite(t0) || !Double.isFinite(t1) || !(t1 > t0)) return Validation.invalid("invalid time window");
        if (traj.startTime() > t0 + 1e-9 || traj.endTime() < t1 - 1e-9)
            return Validation.invalid("trajectory does not cover requested window");
        if (agentShape instanceof CompoundShape) return Validation.unsupported("compound agent shape unsupported");
        Shape3D effective = inflate(agentShape, safetyClearance);
        if (effective == null) return Validation.unsupported("agent shape cannot be inflated by clearance");

        // point velocity check (all points, including i=0 - phase-10 bug)
        for (int i = 0; i < traj.points().size(); i++) {
            TrajectoryPoint p = traj.points().get(i);
            if (!finite(p.position()) || !finite(p.velocity()) || !Double.isFinite(p.heading()))
                return Validation.invalid("non-finite trajectory data at point " + i);
            if (p.velocity().length() > vp.maxSpeed() + 1e-9)
                return Validation.invalid("speed exceeds vmax at point " + i);
        }
        List<TrajectorySegment> segs = traj.segments();
        if (segs.isEmpty()) return Validation.unsupported("trajectory has no explicit motion segments");
        // invariants: contiguous segments, finite states, speed/accel limits
        double prevEnd = segs.get(0).t0();
        for (TrajectorySegment s : segs) {
            if (!s.supported()) return Validation.unsupported("unsupported segment kind");
            if (Math.abs(s.t0() - prevEnd) > 1e-9) return Validation.invalid("segment gap/overlap at t=" + s.t0());
            if (s.v0().length() > vp.maxSpeed() + 1e-9 || s.v1().length() > vp.maxSpeed() + 1e-9)
                return Validation.invalid("speed exceeds vmax in segment");
            if (s.a().length() > Math.max(vp.maxAccel(), vp.maxDecel()) + 1e-9)
                return Validation.invalid("acceleration exceeds limits in segment");
            prevEnd = s.t1();
        }
        // segment-wise collision over the requested window
        for (TrajectorySegment s : segs) {
            double s0 = Math.max(s.t0(), t0), s1 = Math.min(s.t1(), t1);
            if (s1 <= s0 + 1e-12) continue;
            // TRUE interpolated start state at s0 (phase-10 bug: used segment start for cropped window)
            Vector3 pAt = s.positionAt(s0), vAt = s.velocityAt(s0);
            for (DynamicObstacle obs : obstacles) {
                if (s0 < obs.validFrom() || s1 > obs.validTo())
                    return Validation.unsupported("segment outside obstacle prediction window");
                DynamicSweepResult r;
                if (s.kind() == TrajectorySegment.Kind.CONSTANT_ACCELERATION) {
                    int N = subIntervals(s);
                    r = dynamicCcd.sweepAccelerating(effective, Transform3D.translation(pAt), vAt, s.a(),
                            obs, s0, s1, N, ContactPolicy.TOUCHING_IS_COLLISION);
                } else {
                    r = dynamicCcd.sweep(effective, Transform3D.translation(pAt), vAt,
                            obs, s0, s1, ContactPolicy.TOUCHING_IS_COLLISION);
                }
                if (!r.supported()) return Validation.unsupported("dynamic sweep unsupported: " + r.reason());
                if (r.collides(ContactPolicy.TOUCHING_IS_COLLISION))
                    return Validation.invalid("dynamic collision at t=" + r.time());
            }
        }
        return Validation.ok();
    }

    /** Adaptive sub-interval count so motion-approximation error stays below a small tolerance. */
    private int subIntervals(TrajectorySegment s) {
        double a = s.a().length();
        if (a <= 1e-12) return 1;
        // delta = |a| h^2 / 8 <= tol (1e-3 m) -> h <= sqrt(8*tol/a) -> N >= dt/h
        double hMax = Math.sqrt(8 * 1e-3 / a);
        int n = (int) Math.ceil(s.dt() / hMax);
        return Math.max(1, Math.min(4096, n));
    }

    private static boolean finite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }

    private static Shape3D inflate(Shape3D s, double c) {
        if (c == 0) return s;
        if (s instanceof Sphere sp) return new Sphere(sp.radius() + c);
        if (s instanceof BoxShape) {
            // Conservative bounding-sphere inflation: the sphere fully encloses the box, so any
            // collision of the box is also a collision of the sphere (no false negatives).
            AABB b = s.worldBounds(Transform3D.IDENTITY);
            Vector3 ext = new Vector3((b.maxX()-b.minX())/2, (b.maxY()-b.minY())/2, (b.maxZ()-b.minZ())/2);
            Vector3 mid = new Vector3((b.minX()+b.maxX())/2, (b.minY()+b.maxY())/2, (b.minZ()+b.maxZ())/2);
            double r = ext.length() + c;
            // shift origin to box centre via a translated sphere is not expressible with Sphere
            // (centre is in transform); return a marker shape handled below is not possible here,
            // so use a sphere at origin with radius covering the box offset + extent (conservative).
            return new Sphere(r + mid.length());
        }
        return null; // cannot conservatively inflate -> UNSUPPORTED
    }
}
