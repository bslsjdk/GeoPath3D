package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P0-1: EntityPrediction.motionOver(t0,t1) must return the transform at t0 as the
 * MotionSegment start, i.e. p(t0) = p0 + v*(t0 - t_obs). Phase 25 wrongly used the observation
 * position p0 for every interval, so the dynamic CCD evaluated the obstacle at the observation
 * instant instead of the interval start.
 */
class Phase26EntityPredictionTimeTest {
    private static final double F = 64.0;

    private static EntityObservation obs(Vector3 pos, Vector3 vel, long obsTick, long validTo, double errRate) {
        return new EntityObservation(11, "test", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                pos, vel, obsTick, "w", "overworld", validTo, errRate);
    }

    private static void assertMotionStartMatchesTransform(EntityPrediction p, long t0, long t1) {
        MotionSegment seg = p.motionOver(t0, t1);
        assertTrue(seg.supported(), "segment must be supported for constant-velocity prediction");
        assertEquals(p.transformAt(t0).translation().x(), seg.start().translation().x(), 1e-12,
                "segment start x must equal transformAt(t0) for t0=" + t0);
        assertEquals(p.transformAt(t0).translation().y(), seg.start().translation().y(), 1e-12);
        assertEquals(p.transformAt(t0).translation().z(), seg.start().translation().z(), 1e-12);
        assertEquals(t0, seg.from(), 1e-12);
        assertEquals(t1, seg.to(), 1e-12);
        assertTrue(seg.consistentWithTransform(t -> p.transformAt((long) t)),
                "MotionSegment must be consistent with transformAt over [" + t0 + "," + t1 + "]");
    }

    @Test void observationTickZeroQueryAtZero() {
        EntityPrediction p = obs(new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, 100, 0.0).predict();
        assertMotionStartMatchesTransform(p, 0, 10);
    }

    @Test void observationTickZeroQueryAtTen() {
        EntityPrediction p = obs(new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, 100, 0.0).predict();
        assertMotionStartMatchesTransform(p, 10, 20);
        assertEquals(1.0, p.motionOver(10, 20).start().translation().x(), 1e-12);
    }

    @Test void observationTick100QueryAt130() {
        EntityPrediction p = obs(new Vector3(2, F, 0), new Vector3(0.05, 0, 0), 100, 200, 0.0).predict();
        assertMotionStartMatchesTransform(p, 130, 140);
        assertEquals(2 + 0.05 * 30, p.motionOver(130, 140).start().translation().x(), 1e-12);
    }

    @Test void positiveNegativeZeroVelocities() {
        for (double vx : new double[]{0.12, -0.12, 0.0}) {
            for (double vz : new double[]{0.05, -0.05, 0.0}) {
                EntityPrediction p = obs(new Vector3(5, F, -3), new Vector3(vx, 0, vz), 20, 120, 0.01).predict();
                assertMotionStartMatchesTransform(p, 20, 30);
                assertMotionStartMatchesTransform(p, 45, 60);
                assertMotionStartMatchesTransform(p, 100, 110);
                MotionSegment seg = p.motionOver(45, 60);
                assertEquals(vx == 0 && vz == 0 ? MotionSegment.Kind.STATIC : MotionSegment.Kind.CONSTANT_VELOCITY,
                        seg.kind());
            }
        }
    }

    @Test void threeDimensionalVelocity() {
        EntityPrediction p = obs(new Vector3(1, F, 2), new Vector3(0.1, -0.08, 0.06), 0, 80, 0.0).predict();
        assertMotionStartMatchesTransform(p, 0, 5);
        assertMotionStartMatchesTransform(p, 15, 30);
        assertMotionStartMatchesTransform(p, 60, 70);
    }

    @Test void zeroVelocityIsStaticAtItsTruePosition() {
        EntityPrediction p = obs(new Vector3(4, F, 4), new Vector3(0, 0, 0), 10, 100, 0.0).predict();
        MotionSegment seg = p.motionOver(50, 70);
        assertEquals(MotionSegment.Kind.STATIC, seg.kind());
        assertEquals(4.0, seg.start().translation().x(), 1e-12);
        assertEquals(4.0, seg.start().translation().z(), 1e-12);
    }

    // ---- independent analytic box-vs-box collision reference ----
    private static boolean analyticBoxCollision(Vector3 a0, Vector3 va, Vector3 o0, Vector3 vo,
                                                Vector3 halfA, Vector3 halfO, double err, double T) {
        Vector3 d = a0.subtract(o0);
        Vector3 dv = va.subtract(vo);
        double lo = 0, hi = T;
        double[] dd = {d.x(), d.y(), d.z()};
        double[] vv = {dv.x(), dv.y(), dv.z()};
        double[] rr = {halfA.x() + halfO.x() + err, halfA.y() + halfO.y() + err, halfA.z() + halfO.z() + err};
        for (int i = 0; i < 3; i++) {
            if (Math.abs(vv[i]) < 1e-15) {
                if (Math.abs(dd[i]) > rr[i]) return false;
                continue;
            }
            double tA = (-rr[i] - dd[i]) / vv[i];
            double tB = (rr[i] - dd[i]) / vv[i];
            double enter = Math.min(tA, tB), exit = Math.max(tA, tB);
            lo = Math.max(lo, enter);
            hi = Math.min(hi, exit);
            if (lo > hi) return false;
        }
        return hi >= 0 && lo <= T;
    }

    private static io.geopath3d.dynamic.DynamicObstacle adapter(EntityPrediction p) {
        BoxShape obShape = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        return new io.geopath3d.dynamic.DynamicObstacle() {
            public long id() { return 11; }
            public io.geopath3d.geometry.Shape3D shape() { return obShape; }
            public Transform3D transformAt(double t) { return p.transformAt((long) t); }
            public AABB boundsOver(double a, double b) { return p.conservativeBoundsOver((long) a, (long) b); }
            public double validFrom() { return p.validFromTick(); }
            public double validTo() { return p.validToTick(); }
            public double errorAt(double t) { return p.errorAt((long) t); }
            public MotionSegment motionOver(double a, double b) { return p.motionOver((long) a, (long) b); }
            public double maxErrorOver(double a, double b) { return p.maxErrorOver((long) a, (long) b); }
        };
    }

    @Test void collisionResultMatchesIndependentAnalyticReferenceForDelayedIntervals() {
        Vector3 oPos = new Vector3(6.0, F, 0.0);
        Vector3 oVel = new Vector3(-0.1, 0, 0);
        EntityPrediction p = obs(oPos, oVel, 0, 200, 0.02).predict();
        Vector3 halfA = new Vector3(0.3, 0.9, 0.3);
        Vector3 halfO = new Vector3(0.3, 0.9, 0.3);
        DynamicCollisionDetector det = new DynamicCollisionDetector();
        BoxShape agent = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        int agree = 0;
        for (int t0 = 0; t0 <= 80; t0 += 2) {
            long t1 = t0 + 10;
            Vector3 a0 = new Vector3(0.1 * t0, F, 0.0);
            Vector3 oAtT0 = p.transformAt(t0).translation();
            double err = p.maxErrorOver(t0, t1);
            boolean refHit = analyticBoxCollision(a0, new Vector3(0.1, 0, 0), oAtT0, oVel, halfA, halfO, err, 10);
            var r = det.sweep(agent, Transform3D.translation(a0), new Vector3(0.1, 0, 0),
                    adapter(p), t0, t1, ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(), "prediction must be supported: " + r.reason());
            assertEquals(refHit, r.collides(ContactPolicy.ALLOW_TOUCHING),
                    "prediction vs independent reference mismatch at t0=" + t0);
            if (refHit) agree++;
        }
        assertTrue(agree > 0, "test must include at least one collision interval");
    }

    @Test void randomizedObservationsVelocitiesAndQueryTimesAgainstReference() {
        Random rnd = new Random(20261224L);
        DynamicCollisionDetector det = new DynamicCollisionDetector();
        BoxShape agent = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        BoxShape obShape = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        int collisions = 0, clears = 0;
        for (int iter = 0; iter < 1500; iter++) {
            long obsTick = rnd.nextInt(200);
            long validTo = obsTick + 20 + rnd.nextInt(120);
            Vector3 oPos = new Vector3(rnd.nextDouble() * 8 - 4, F, rnd.nextDouble() * 8 - 4);
            Vector3 oVel = new Vector3(rnd.nextDouble() * 0.4 - 0.2, rnd.nextDouble() * 0.1 - 0.05,
                    rnd.nextDouble() * 0.4 - 0.2);
            double errRate = rnd.nextDouble() * 0.02;
            EntityPrediction p = obs(oPos, oVel, obsTick, validTo, errRate).predict();
            long t0 = obsTick + rnd.nextInt((int) Math.max(1, validTo - obsTick - 1));
            long t1 = Math.min(validTo, t0 + 1 + rnd.nextInt(12));
            Vector3 a0 = new Vector3(rnd.nextDouble() * 8 - 4, F, rnd.nextDouble() * 8 - 4);
            Vector3 va = new Vector3(rnd.nextDouble() * 0.4 - 0.2, 0, rnd.nextDouble() * 0.4 - 0.2);
            MotionSegment seg = p.motionOver(t0, t1);
            assertTrue(seg.supported());
            assertEquals(p.transformAt(t0).translation().x(), seg.start().translation().x(), 1e-12);
            assertEquals(p.transformAt(t0).translation().y(), seg.start().translation().y(), 1e-12);
            assertEquals(p.transformAt(t0).translation().z(), seg.start().translation().z(), 1e-12);
            double err = p.maxErrorOver(t0, t1);
            boolean refHit = analyticBoxCollision(a0, va, p.transformAt(t0).translation(), oVel,
                    new Vector3(0.3, 0.9, 0.3), new Vector3(0.3, 0.9, 0.3), err, t1 - t0);
            var r = det.sweep(agent, Transform3D.translation(a0), va, adapter(p), t0, t1,
                    ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(), r.reason());
            boolean hit = r.collides(ContactPolicy.ALLOW_TOUCHING);
            assertEquals(refHit, hit, "random mismatch iter=" + iter + " obs=" + obsTick + " t0=" + t0
                    + " t1=" + t1 + " oPos=" + oPos + " oVel=" + oVel + " a0=" + a0 + " va=" + va);
            if (hit) collisions++; else clears++;
        }
        assertTrue(collisions > 20 && clears > 20, "need both outcomes: hit=" + collisions + " clear=" + clears);
    }
}
