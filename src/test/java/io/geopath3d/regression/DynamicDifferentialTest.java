package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-9: 100 fixed-seed scenes, dynamic CCD vs independent analytic solution. */
class DynamicDifferentialTest {
    private static final long SEED = 20261221L;
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    /** Independent analytic first-contact time for two spheres with relative velocity. */
    private static Double analytic(Vector3 pa, Vector3 pb, Vector3 vRel, double R, double dt) {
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

    @Test void hundredScenesMatchAnalytic() {
        Random rnd = new Random(SEED);
        int hits = 0, misses = 0;
        for (int i = 0; i < 100; i++) {
            double rA = 0.2 + rnd.nextDouble() * 0.8, rB = 0.2 + rnd.nextDouble() * 0.8;
            Vector3 pa = new Vector3(rnd.nextDouble()*10, rnd.nextDouble()*4, rnd.nextDouble()*10);
            Vector3 pb = new Vector3(rnd.nextDouble()*10, rnd.nextDouble()*4, rnd.nextDouble()*10);
            Vector3 va = new Vector3(rnd.nextDouble()*8-4, rnd.nextDouble()*2-1, rnd.nextDouble()*8-4);
            Vector3 vb = new Vector3(rnd.nextDouble()*8-4, rnd.nextDouble()*2-1, rnd.nextDouble()*8-4);
            double dt = 1 + rnd.nextDouble() * 4;
            var obs = new ConstantVelocityObstacle(i, new Sphere(rB), Transform3D.translation(pb), vb, 0, 10, 0);
            var r = det.sweep(new Sphere(rA), Transform3D.translation(pa), va, obs, 0, dt, ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(), "scene " + i + " unsupported");
            Double expected = analytic(pa, pb, va.subtract(vb), rA + rB, dt);
            if (expected == null) {
                assertFalse(r.hit(), "scene " + i + " false positive");
                misses++;
            } else {
                assertTrue(r.hit(), "scene " + i + " false negative (漏检)");
                assertEquals(expected, r.time(), 1e-7, "scene " + i + " contact time mismatch");
                hits++;
            }
        }
        assertTrue(hits > 0 && misses > 0, "need both hit and miss scenes for meaningful diff");
    }

    @Test void hundredScenesNoFalseNegativeAtHighSpeed() {
        Random rnd = new Random(SEED + 1);
        for (int i = 0; i < 100; i++) {
            // force a head-on collision: place obstacle directly ahead, high relative speed
            double speed = 50 + rnd.nextDouble() * 950;
            Vector3 pa = Vector3.ZERO, pb = new Vector3(5, 0, 0);
            Vector3 va = new Vector3(speed, 0, 0), vb = Vector3.ZERO;
            var obs = new ConstantVelocityObstacle(1000+i, new Sphere(0.5), Transform3D.translation(pb), vb, 0, 10, 0);
            var r = det.sweep(new Sphere(0.5), Transform3D.translation(pa), va, obs, 0, 1, ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.hit(), "high-speed scene " + i + " must not miss head-on collision");
            Double expected = analytic(pa, pb, va, 1.0, 1.0);
            assertNotNull(expected);
            assertEquals(expected, r.time(), 1e-7);
        }
    }
}
