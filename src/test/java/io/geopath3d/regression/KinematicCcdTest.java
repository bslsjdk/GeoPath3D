package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-11: conservative accelerating-agent CCD against dense-sampling reference. */
class KinematicCcdTest {
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    /** Dense sampling reference for |r0 + vrel0*t + 0.5*a*t^2| = R. */
    private static double denseFirstContact(Vector3 r0, Vector3 v0, Vector3 a, double R, double T, int n) {
        double dt = T / n;
        for (int i = 0; i <= n; i++) {
            double t = i * dt;
            Vector3 r = r0.add(v0.scale(t)).add(a.scale(0.5*t*t));
            if (r.length() <= R) return t;
        }
        return Double.NaN;
    }

    @Test void acceleratingAgentDetectsHeadOnNoMiss() {
        // agent at x=0 accelerating +X, obstacle sphere at x=10 static
        Vector3 p0 = new Vector3(0,0,0), v0 = new Vector3(2,0,0), a = new Vector3(4,0,0);
        Vector3 pb = new Vector3(10,0,0);
        double R = 1.0; // agent sphere r=0.5 + obstacle r=0.5
        var obs = new ConstantVelocityObstacle(1, new Sphere(0.5), Transform3D.translation(pb), Vector3.ZERO, 0, 10, 0);
        double ref = denseFirstContact(p0.subtract(pb), v0, a, R, 5, 100000);
        assertTrue(Double.isFinite(ref));
        for (int N : new int[]{1,2,8,32,128}) {
            var r = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a,
                    obs, 0, 5, N, ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(), "N=" + N);
            assertTrue(r.hit(), "N=" + N + " must not miss (conservative)");
            assertTrue(r.time() <= ref + 1e-6, "conservative must detect no later than true contact, N=" + N);
        }
    }

    @Test void subIntervalBoundConverges() {
        Vector3 p0 = Vector3.ZERO, v0 = new Vector3(1,0,0), a = new Vector3(6,0,0);
        Vector3 pb = new Vector3(12,0,0);
        var obs = new ConstantVelocityObstacle(2, new Sphere(0.5), Transform3D.translation(pb), Vector3.ZERO, 0, 10, 0);
        double ref = denseFirstContact(p0.subtract(pb), v0, a, 1.0, 5, 100000);
        double t32 = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a, obs, 0, 5, 32,
                ContactPolicy.ALLOW_TOUCHING).time();
        double t128 = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a, obs, 0, 5, 128,
                ContactPolicy.ALLOW_TOUCHING).time();
        assertTrue(t32 <= ref + 1e-6 && t128 <= ref + 1e-6);
        assertTrue(t128 >= t32 - 1e-6, "more subintervals -> less early detection (monotone convergence)");
        assertTrue(Math.abs(t128 - ref) <= Math.abs(t32 - ref) + 1e-6, "error must not grow with more subintervals");
    }

    @Test void noContactStaysNoHit() {
        Vector3 p0 = Vector3.ZERO, v0 = new Vector3(0.5,0,0), a = new Vector3(0.1,0,0);
        Vector3 pb = new Vector3(50,0,0);
        var obs = new ConstantVelocityObstacle(3, new Sphere(0.5), Transform3D.translation(pb), Vector3.ZERO, 0, 10, 0);
        var r = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a, obs, 0, 2, 16,
                ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertFalse(r.hit(), "far obstacle must not be hit");
    }

    @Test void predictionErrorStillInflates() {
        Vector3 p0 = Vector3.ZERO, v0 = new Vector3(2,0,0), a = new Vector3(1,0,0);
        Vector3 pb = new Vector3(10,0,0);
        var noErr = new ConstantVelocityObstacle(4, new Sphere(0.5), Transform3D.translation(pb), Vector3.ZERO, 0, 10, 0);
        var withErr = new ConstantVelocityObstacle(5, new Sphere(0.5), Transform3D.translation(pb), Vector3.ZERO, 0, 10, 0.5);
        var rNo = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a, noErr, 0, 5, 16, ContactPolicy.ALLOW_TOUCHING);
        var rErr = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(p0), v0, a, withErr, 0, 5, 16, ContactPolicy.ALLOW_TOUCHING);
        if (rNo.hit() && rErr.hit()) assertTrue(rErr.time() <= rNo.time() + 1e-6);
    }
}
