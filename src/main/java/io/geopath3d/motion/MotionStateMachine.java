package io.geopath3d.motion;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;
import io.geopath3d.support.Contact;
import io.geopath3d.support.SupportSurface;
import io.geopath3d.support.SurfaceProvider;

import java.util.List;

/**
 * Minimal motion state machine grounded in support-surface contact tests.
 *
 * Model (explicit physical assumptions):
 *  - vertical velocity only; horizontal motion is not integrated here (trajectory layer handles it).
 *  - gravity g > 0 downward; no air control, no friction, no restitution.
 *  - landing uses a SWEEP of the foot point over the step: prevents tunnelling through thin
 *    surfaces at large dt (phase-4 requirement).
 *  - a symmetric contact band (eps) prevents state flicker from floating-point noise.
 *
 * Only two states (GROUNDED/AIRBORNE); jumping is an external impulse to velocity.y>0 while
 * GROUNDED, falling is negative vy while AIRBORNE.
 */
public final class MotionStateMachine {
    private final double gravity;
    private final SurfaceProvider surfaces;
    private final NumericTolerance tol;

    public MotionStateMachine(double gravity, SurfaceProvider surfaces) {
        if (!(gravity > 0) || !Double.isFinite(gravity)) throw new IllegalArgumentException("gravity must be > 0");
        if (surfaces == null) throw new IllegalArgumentException("surfaces required");
        this.gravity = gravity; this.surfaces = surfaces; this.tol = NumericTolerance.DEFAULT;
    }

    public double gravity() { return gravity; }

    /** Advance one step. Returns the (possibly same) body with updated state. */
    public MotionBody step(MotionBody body, double dt, double footOffset, double footprintHalfWidth) {
        if (!(dt > 0) || !Double.isFinite(dt)) throw new IllegalArgumentException("dt must be > 0 and finite");
        Vector3 p = body.position(), v = body.velocity();
        double eps = tol.lengthEpsilon(Math.max(Math.abs(p.y()), 1.0));
        double vy = v.y();

        if (body.state() == MotionState.GROUNDED) {
            // Stay grounded only if support still exists within the symmetric contact band.
            double supportY = highestSupport(p, footOffset, footprintHalfWidth, eps);
            if (supportY == Double.NEGATIVE_INFINITY) {
                body.set(p, new Vector3(v.x(), 0, v.z()), MotionState.AIRBORNE, p.y());
                return body;
            }
            // snap to surface (within eps); no downward penetration
            Vector3 np = new Vector3(p.x(), supportY - footOffset, p.z());
            body.set(np, new Vector3(v.x(), 0, v.z()), MotionState.GROUNDED, supportY);
            return body;
        }

        // AIRBORNE: integrate gravity; sweep foot segment for landing.
        double newVy = vy - gravity * dt;
        double y0 = p.y() + footOffset;      // foot y at start
        double y1 = y0 + (vy + newVy) * 0.5 * dt; // trapezoidal (exact for constant accel)
        // Only test landing while descending/level. During ascent the foot starts at the
        // support surface, so a naive sweep would immediately re-land the jump at t=0.
        double landingY = (newVy <= 0 || y1 <= y0)
                ? sweptLanding(p.x(), y0, y1, p.z(), footprintHalfWidth, eps)
                : Double.NEGATIVE_INFINITY;
        if (landingY != Double.NEGATIVE_INFINITY) {
            Vector3 np = new Vector3(p.x(), landingY - footOffset, p.z());
            body.set(np, new Vector3(v.x(), 0, v.z()), MotionState.GROUNDED, landingY);
            return body;
        }
        Vector3 np = new Vector3(p.x(), p.y() + (vy + newVy) * 0.5 * dt, p.z());
        body.set(np, new Vector3(v.x(), newVy, v.z()), MotionState.AIRBORNE, body.groundY());
        return body;
    }

    /** Highest support surface top near the foot within +/- eps. */
    private double highestSupport(Vector3 p, double footOffset, double half, double eps) {
        double footY = p.y() + footOffset;
        double best = Double.NEGATIVE_INFINITY;
        for (SupportSurface s : surfaces.surfaces(null)) {
            Contact c = s.contact(p.x() - half, p.x() + half, p.z() - half, p.z() + half,
                    footY, eps, tol);
            if (!c.touching()) continue;
            // surface y at footprint center from plane equation when available
            double sy = s.heightAt(p.x(), p.z());
            if (!Double.isNaN(sy) && Math.abs(sy - footY) <= eps + tol.lengthEpsilon(footY)) best = Math.max(best, sy);
        }
        return best;
    }

    /** Swept landing: find highest surface crossing from y0 down to y1 (monotone fall). */
    private double sweptLanding(double x, double y0, double y1, double z, double half, double eps) {
        double hi = Math.max(y0, y1), lo = Math.min(y0, y1);
        double best = Double.NEGATIVE_INFINITY;
        for (SupportSurface s : surfaces.surfaces(null)) {
            double sy = s.heightAt(x, z);
            if (!Double.isNaN(sy) && sy >= lo - eps && sy <= hi + eps) best = Math.max(best, sy);
        }
        return best;
    }

}
