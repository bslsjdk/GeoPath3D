package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P0-2: 3D motion classification + error model.
 *
 * The Phase 25 FabricEntityObservationSource only checked X/Z velocity deltas, so a jumping,
 * falling or landing entity (large Y changes) was classified CONSTANT_VELOCITY with a tiny
 * linear error. New contract:
 *  - Strict constant velocity (model A) only when ALL THREE velocity components are stable and
 *    the linear error bound covers the observed deviation.
 *  - Bounded acceleration (model B) with a proven acceleration upper bound a_max:
 *        e(t) >= e0 + e_v*dt + 0.5*a_max*dt^2
 *  - Everything unprovable (teleport, jump, landing, sudden acceleration, non-finite velocity,
 *    insufficient history) -> UNKNOWN (never accepted as static or constant velocity).
 */
class Phase26MotionModelTest {
    private static final double F = 64.0;

    private static EntityMotionTracker tracker() {
        return new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
    }

    private static EntityMotionTracker.Classification feed(EntityMotionTracker t, Vector3 pos0, Vector3 vel,
                                                            int ticks) {
        EntityMotionTracker.Classification last = null;
        for (int i = 0; i < ticks; i++) {
            last = t.record(1L, new Vector3(pos0.x() + vel.x() * i, pos0.y() + vel.y() * i,
                    pos0.z() + vel.z() * i), vel);
        }
        return last;
    }

    @Test void strictConstantVelocityRequiresAllThreeAxesStable() {
        EntityMotionTracker t = tracker();
        var c = feed(t, new Vector3(0, F, 0), new Vector3(0.1, 0, 0.05), 5);
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(), c.reason());
        assertTrue(c.baseError() >= 0 && c.velocityError() >= 0);
        assertEquals(0.0, c.accelBound(), 1e-15);
    }

    @Test void yVelocityChangeIsNotConstantVelocity() {
        EntityMotionTracker t = tracker();
        // horizontal velocity constant, vertical velocity changes like a fall (gravity -0.08/tick)
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 6; i++) {
            double vy = -0.08 * i;
            c = t.record(1L, new Vector3(0, F + 0.1 * i, 0), new Vector3(0.1, vy, 0));
        }
        // not strict constant velocity: model B (bounded accel) or UNKNOWN, never A
        assertNotEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(),
                "Y-axis change must not be classified constant velocity");
        if (c.model() == EntityMotionTracker.Model.BOUNDED_ACCELERATION) {
            assertTrue(c.accelBound() > 0, "bounded acceleration needs a positive bound");
        }
    }

    @Test void fallingEntityUsesBoundedAccelerationError() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        double y = F;
        for (int i = 0; i < 6; i++) {
            double vy = -0.0784 - 0.08 * i;
            c = t.record(1L, new Vector3(0, y, 0), new Vector3(0, vy, 0));
            y += vy; // physically consistent position integration (velocity matches displacement)
        }
        assertEquals(EntityMotionTracker.Model.BOUNDED_ACCELERATION, c.model(), c.reason());
        assertTrue(c.accelBound() > 0);
        // envelope grows quadratically: e(dt) = e0 + ev*dt + 0.5*a*dt^2
        double e1 = c.errorAt(1);
        double e2 = c.errorAt(2);
        double e4 = c.errorAt(4);
        assertEquals(c.baseError() + c.velocityError() + 0.5 * c.accelBound(), e1, 1e-12);
        assertEquals(c.baseError() + 2 * c.velocityError() + 2.0 * c.accelBound(), e2, 1e-12);
        assertEquals(c.baseError() + 4 * c.velocityError() + 8.0 * c.accelBound(), e4, 1e-12);
        // superlinear: doubling the horizon more than doubles the extra error
        assertTrue(e4 - c.baseError() > 2 * (e2 - c.baseError()));
    }

    @Test void jumpLandingAndTeleportAreUnknown() {
        // jump: large instantaneous vertical velocity change
        EntityMotionTracker t1 = tracker();
        EntityMotionTracker.Classification c1 = null;
        for (int i = 0; i < 5; i++) c1 = t1.record(1L, new Vector3(0, F, 0), new Vector3(0, 0, 0));
        c1 = t1.record(1L, new Vector3(0, F + 0.4, 0), new Vector3(0, 0.42, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c1.model(), "jump must be UNKNOWN: " + c1.reason());

        // landing: large negative vertical velocity change
        EntityMotionTracker t2 = tracker();
        EntityMotionTracker.Classification c2 = null;
        for (int i = 0; i < 5; i++) c2 = t2.record(1L, new Vector3(0, F + 0.4 * i, 0), new Vector3(0, -0.0784 - 0.08 * i, 0));
        c2 = t2.record(1L, new Vector3(0, F, 0), new Vector3(0, -0.0784, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c2.model(), "landing must be UNKNOWN: " + c2.reason());

        // teleport: position jump far beyond any velocity
        EntityMotionTracker t3 = tracker();
        EntityMotionTracker.Classification c3 = null;
        for (int i = 0; i < 5; i++) c3 = t3.record(1L, new Vector3(0, F, 0), new Vector3(0.1, 0, 0));
        c3 = t3.record(1L, new Vector3(50, F, 0), new Vector3(0.1, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c3.model(), "teleport must be UNKNOWN: " + c3.reason());
    }

    @Test void suddenAccelerationBeyondBoundIsUnknown() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 4; i++) c = t.record(1L, new Vector3(i * 0.05, F, 0), new Vector3(0.05, 0, 0));
        // sudden acceleration: velocity jumps by 0.4 in one tick
        c = t.record(1L, new Vector3(0.3, F, 0), new Vector3(0.45, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c.model(), "sudden acceleration must be UNKNOWN: " + c.reason());
    }

    @Test void nonFiniteVelocityAndInsufficientHistoryAreUnknown() {
        EntityMotionTracker t = tracker();
        // Vector3 forbids NaN components, so the non-finite case arrives as a null observation
        var c = t.record(1L, new Vector3(0, F, 0), null);
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c.model());
        EntityMotionTracker t2 = tracker();
        var c2 = t2.record(1L, new Vector3(0, F, 0), new Vector3(0.1, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c2.model(), "one sample cannot prove a model");
        // large finite velocity (beyond any plausible entity motion) also unknown
        EntityMotionTracker t3 = tracker();
        EntityMotionTracker.Classification c3 = null;
        for (int i = 0; i < 5; i++) c3 = t3.record(1L, new Vector3(i * 5.0, F, 0), new Vector3(5.0, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c3.model(), "implausible speed must be UNKNOWN");
    }

    @Test void horizontalTurnIsNotConstantVelocity() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 4; i++) c = t.record(1L, new Vector3(0.1 * i, F, 0), new Vector3(0.1, 0, 0));
        c = t.record(1L, new Vector3(0.4, F, 0.05), new Vector3(0, 0, 0.1)); // turn 90 degrees
        assertNotEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(),
                "horizontal turn must not stay strict constant velocity");
    }

    @Test void observationAndPredictionCarryQuadraticErrorModel() {
        EntityObservation obs = EntityObservation.boundedAcceleration(5, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(1, F, 1), new Vector3(0.05, -0.1, 0), 100, "w", "overworld",
                160, 0.05, 0.01, 0.12);
        assertEquals("BOUNDED_ACCELERATION", obs.motionCapability());
        EntityPrediction p = obs.predict();
        double dt = 20;
        double expected = 0.05 + 0.01 * dt + 0.5 * 0.12 * dt * dt;
        assertEquals(expected, p.errorAt(100 + (long) dt), 1e-12);
        assertEquals(expected, p.maxErrorOver(100, 100 + (long) dt), 1e-12);
        // envelope is monotone non-decreasing in t
        assertTrue(p.errorAt(150) >= p.errorAt(120));
    }

    @Test void constantVelocityObservationKeepsLinearErrorModel() {
        EntityObservation obs = new EntityObservation(7, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, "w", "overworld", 100, 0.02);
        EntityPrediction p = obs.predict();
        assertEquals("CONSTANT_VELOCITY", p.motionKind());
        assertEquals(0.02 * 10, p.maxErrorOver(0, 10), 1e-12);
        assertEquals(0.0, p.errorAt(0), 1e-15);
    }

    @Test void conservativeBoundsCoverDelayedInterval() {
        EntityObservation obs = new EntityObservation(7, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, "w", "overworld", 100, 0.0);
        EntityPrediction p = obs.predict();
        // delayed interval [50,60]: obstacle is at x=5..6, not at x=0..1
        AABB b = p.conservativeBoundsOver(50, 60);
        assertTrue(b.minX() <= 5.0 - 0.3 + 1e-9, "bounds must cover position at t0: " + b.minX());
        assertTrue(b.maxX() >= 6.0 + 0.3 - 1e-9, "bounds must cover position at t1: " + b.maxX());
        // bounds at observation time would wrongly be [0-0.3, 1+0.3]
        assertTrue(b.minX() > 4.0, "bounds must not be anchored at the observation instant");
    }
}
