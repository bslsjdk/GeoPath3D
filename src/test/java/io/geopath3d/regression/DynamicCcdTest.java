package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-9: two-moving-body CCD against independent analytic solutions. */
class DynamicCcdTest {
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();
    private static final double T0 = 0.0, T1 = 10.0;

    private static ConstantVelocityObstacle sphereObs(long id, Vector3 p, double r, Vector3 v) {
        return new ConstantVelocityObstacle(id, new Sphere(r), Transform3D.translation(p), v, T0, T1, 0);
    }

    /** Independent quadratic: two spheres, relative velocity, first contact in [0,dt]. */
    private static Double analyticT(Vector3 pa, Vector3 pb, Vector3 vRel, double R, double dt) {
        Vector3 d = pa.subtract(pb);
        double c = d.lengthSquared() - R * R;
        if (c <= 0) return 0.0;
        double b = 2 * d.dot(vRel), a = vRel.lengthSquared();
        if (a <= 0) return null;
        double disc = b * b - 4 * a * c;
        if (disc < 0) return null;
        double tau = (-b - Math.sqrt(disc)) / (2 * a);
        return (tau >= 0 && tau <= dt) ? tau : null;
    }

    @Test void headOnConstantVelocityMatchesAnalytic() {
        Vector3 pa = new Vector3(0, 0, 0), pb = new Vector3(10, 0, 0);
        Vector3 va = new Vector3(2, 0, 0), vb = new Vector3(-2, 0, 0);
        var obs = sphereObs(1, pb, 1.0, vb);
        var r = det.sweep(new Sphere(1.0), Transform3D.translation(pa), va, obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertTrue(r.hit());
        Double expected = analyticT(pa, pb, va.subtract(vb), 2.0, T1 - T0);
        assertNotNull(expected);
        assertEquals(expected, r.time(), 1e-9, "must match independent analytic contact time");
    }

    @Test void sameDirectionNeverCatchesWhenSlower() {
        Vector3 pa = new Vector3(0, 0, 0), pb = new Vector3(5, 0, 0);
        Vector3 va = new Vector3(1, 0, 0), vb = new Vector3(3, 0, 0);
        var obs = sphereObs(2, pb, 1.0, vb);
        var r = det.sweep(new Sphere(1.0), Transform3D.translation(pa), va, obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertFalse(r.hit(), "slower agent behind faster obstacle must not collide");
    }

    @Test void crossingPathsMatchAnalytic() {
        Vector3 pa = new Vector3(0, 0, 0), pb = new Vector3(5, 5, 0);
        Vector3 va = new Vector3(2, 0, 0), vb = new Vector3(0, -2, 0);
        var obs = sphereObs(3, pb, 0.5, vb);
        var r = det.sweep(new Sphere(0.5), Transform3D.translation(pa), va, obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        Double expected = analyticT(pa, pb, va.subtract(vb), 1.0, T1 - T0);
        if (expected == null) assertFalse(r.hit());
        else { assertTrue(r.hit()); assertEquals(expected, r.time(), 1e-9); }
    }

    @Test void highSpeedCrossingIsNotMissed() {
        // agent crosses a small obstacle in one huge step -> analytic must still catch
        Vector3 pa = new Vector3(0, 0, 0), pb = new Vector3(5, 0, 0);
        Vector3 va = new Vector3(1000, 0, 0), vb = Vector3.ZERO;
        var obs = sphereObs(4, pb, 0.5, vb);
        var r = det.sweep(new Sphere(0.5), Transform3D.translation(pa), va, obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.hit(), "high-speed crossing must not be missed");
        Double expected = analyticT(pa, pb, va, 1.0, T1 - T0);
        assertNotNull(expected);
        assertEquals(expected, r.time(), 1e-9);
    }

    @Test void bothStaticInitialOverlapAndClear() {
        var obs = sphereObs(5, new Vector3(0.5, 0, 0), 1.0, Vector3.ZERO);
        var overlap = det.sweep(new Sphere(1.0), Transform3D.IDENTITY, Vector3.ZERO,
                obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(overlap.hit(), "initial overlap must be detected");
        var clear = det.sweep(new Sphere(1.0), Transform3D.IDENTITY, Vector3.ZERO,
                sphereObs(6, new Vector3(5, 0, 0), 1.0, Vector3.ZERO), T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(clear.supported());
        assertFalse(clear.hit());
    }

    @Test void tangencyIsContactNotCollisionUnderAllowTouching() {
        // Phase-9 finding: sweepSphereSphere gave a finite tPenetration for exact tangency,
        // making ALLOW_TOUCHING wrongly report collision. Tangency must be tPen=NaN.
        ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
        // two spheres r=1, centers 2 apart, moving so they just touch at t=0.5
        Vector3 ca = new Vector3(0, 0, 0), cb = new Vector3(4, 0, 0);
        // agent moves +X by 2 over the sweep -> at t=0.5 centers are 2 apart = R => tangency
        var r = ccd.sweepSphereSphere(ca, 1.0, new Vector3(2, 0, 0), cb, 1.0, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertTrue(r.hit(), "must report contact");
        assertTrue(Double.isNaN(r.tPenetration()), "tangency must have NaN penetration time");
        assertFalse(r.collides(ContactPolicy.ALLOW_TOUCHING), "ALLOW_TOUCHING must accept tangency");
        assertTrue(r.collides(ContactPolicy.TOUCHING_IS_COLLISION), "strict policy must reject tangency");
    }

    @Test void rotationIsExplicitlyRejected() {
        var obs = sphereObs(7, new Vector3(5, 0, 0), 1.0, Vector3.ZERO);
        Quaternion q = Quaternion.fromAxisAngle(Vector3.UNIT_Y, Math.PI / 4);
        Transform3D rotating = Transform3D.rotation(q);
        var r = det.sweep(new Sphere(1.0), rotating.withTranslation(Vector3.ZERO), new Vector3(2, 0, 0),
                obs, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "rotating body must be explicitly rejected");
        assertNotNull(r.reason());
    }

    @Test void predictionWindowBoundaryRejected() {
        var obs = new ConstantVelocityObstacle(8, new Sphere(1), Transform3D.IDENTITY,
                Vector3.ZERO, 0, 5, 0);
        var r = det.sweep(new Sphere(0.5), Transform3D.IDENTITY, new Vector3(1, 0, 0),
                obs, 0, 6, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "time beyond prediction window must be rejected");
    }
}
