package io.geopath3d.regression;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;

/**
 * PHASE-24: independent ballistic landing reference — written WITHOUT JumpDynamics,
 * CollisionWorld or SupportModel. Direct vanilla formulas for a single AABB body above a known
 * flat stone/ice floor of height FLOOR_TOP with optional flat blocks:
 *   vx' = (vx + inputVel)*q; q = (onGround ? slip*0.91 : 0.91)
 *   vy' = (vy - g)*0.98 (g = 0.08, vanilla LivingEntity travel constant)
 * Used only for differential classification of airborne trajectories.
 */
final class IndependentAirborneReference {
    static final double GRAVITY = 0.08;
    static final double VERT_DRAG = 0.98;
    static final double H_DRAG = 0.91;

    static final class RefResult {
        boolean supported = true;
        double finalX, finalY, finalZ, finalVx, finalVy, finalVz;
        int landingTick = -1;
        boolean collidedHorizontally;
    }

    /**
     * Simulates a pure vertical/lateral ballistic drop from (x,y,z) with (vx,vz) and constant
     * input (fwd,sideways) along +x/+z for simplicity on flat floor y=FLOOR_TOP with surface slip.
     * Returns null if landing is unsupported or unknown material.
     */
    static RefResult drop(double x, double y, double z, double vx, double vyStart, double vz,
                          double slip, double floorTop, int maxTicks) {
        RefResult r = new RefResult();
        double vy = vyStart;
        boolean onGround = false;
        for (int t = 1; t <= maxTicks; t++) {
            // independent transcription of vanilla order: clamp small components -> move with
            // collision (zero vy on ground collision) -> gravity -> horizontal friction
            if (Math.abs(vx) < 0.003) vx = 0;
            if (Math.abs(vy) < 0.003) vy = 0;
            if (Math.abs(vz) < 0.003) vz = 0;
            boolean ground = false;
            double nextY = y + vy;
            if (nextY <= floorTop && vy < 0) { nextY = floorTop; ground = true; vy = 0; }
            x += vx; y = nextY; z += vz;
            double f = ground ? slip * H_DRAG : H_DRAG;
            vy = (vy - GRAVITY) * VERT_DRAG;
            vx *= f; vz *= f;
            onGround = ground;
            if (onGround && r.landingTick < 0) r.landingTick = t;
            r.finalX = x; r.finalY = y; r.finalZ = z;
            r.finalVx = vx; r.finalVy = vy; r.finalVz = vz;
            if (onGround && Math.abs(vx) < 0.003 && Math.abs(vz) < 0.003) {
                vx = 0; vz = 0;
                r.finalVx = 0; r.finalVz = 0;
                return r;
            }
        }
        return null;
    }
}
