package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 red tests for the immutable entity observation model + prediction contract:
 *  - observations hold only immutable numbers/geometry (no Minecraft types);
 *  - prediction window [validFromTick, validToTick] in TICKS, exclusive extrapolation;
 *  - UNKNOWN motion never treated as static, error never zero;
 *  - EXPIRED queries rejected (no extrapolation beyond validTo);
 *  - error growth enters geometry via maxErrorOver.
 */
class Phase25EntityModelTest {
    private static EntityObservation obs(int id, double x, double z, double vx, double vz,
                                         int observedTick, int validTo, double errorRate) {
        return new EntityObservation(id, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.95, 0.3)),
                new Vector3(x, 64.0, z), new Vector3(vx, 0, vz), observedTick,
                "world-A", "overworld", validTo, errorRate);
    }

    @Test void observationIsImmutableDataOnly() {
        EntityObservation o = obs(7, 5, 5, 0.1, 0.0, 100, 140, 0.01);
        assertEquals(7, o.entityId());
        assertEquals("world-A", o.worldToken());
        assertEquals(100, o.observedTick());
        assertEquals(140, o.validToTick());
        // immutability: modifying returned arrays impossible (no arrays exposed) — verify fields
        assertEquals(0.1, o.velocity().x(), 1e-12);
    }

    @Test void constantVelocityPredictionInsideWindowAndErrorGrowth() {
        EntityObservation o = obs(7, 5, 5, 0.1, 0.0, 100, 140, 0.02);
        EntityPrediction p = o.predict();
        assertNotNull(p);
        assertEquals("CONSTANT_VELOCITY", p.motionKind());
        var at10 = p.transformAt(110); // 10 ticks ahead
        assertEquals(5.0 + 0.1 * 10, at10.translation().x(), 1e-9);
        // error grows: maxErrorOver(100,110) = 0.02*10
        assertEquals(0.2, p.maxErrorOver(100, 110), 1e-12);
        assertEquals(0.4, p.maxErrorOver(100, 120), 1e-12);
    }

    @Test void predictionOutsideWindowIsRejected() {
        EntityObservation o = obs(7, 5, 5, 0.1, 0.0, 100, 140, 0.01);
        EntityPrediction p = o.predict();
        assertThrows(IllegalArgumentException.class, () -> p.transformAt(141));
        assertThrows(IllegalArgumentException.class, () -> p.maxErrorOver(139, 142));
        // motionOver outside window -> UNKNOWN (never static)
        var seg = p.motionOver(139, 142);
        assertEquals(io.geopath3d.dynamic.MotionSegment.Kind.UNKNOWN, seg.kind());
    }

    @Test void expiredObservationHasNoPrediction() {
        EntityObservation o = obs(7, 5, 5, 0.1, 0.0, 100, 140, 0.01);
        assertFalse(o.isExpiredAt(140));
        assertTrue(o.isExpiredAt(141));
        // expired: predict() refuses (no extrapolation)
        assertThrows(IllegalStateException.class, () -> o.predict(141));
    }

    @Test void unknownMotionNeverStaticAndNeverZeroError() {
        EntityObservation unknown = EntityObservation.unknownMotion(9, "creeper",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.7, 0.3)),
                new Vector3(3, 64, 3), new Vector3(0.5, 0, 0.5), 50,
                "world-A", "overworld");
        EntityPrediction p = unknown.predict();
        assertEquals("UNKNOWN", p.motionKind());
        // velocity must NOT be silently zeroed in the model
        assertEquals(0.5, p.observedVelocity().x(), 1e-12);
        // error bound unknown -> NaN (never 0)
        assertTrue(Double.isNaN(p.maxErrorOver(50, 60)));
        var seg = p.motionOver(50, 60);
        assertEquals(io.geopath3d.dynamic.MotionSegment.Kind.UNKNOWN, seg.kind());
    }

    @Test void conservativeUnknownEnvelopeIsBounded() {
        EntityObservation unknown = EntityObservation.unknownMotion(9, "creeper",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.7, 0.3)),
                new Vector3(3, 64, 3), new Vector3(0.5, 0, 0.5), 50,
                "world-A", "overworld");
        EntityPrediction p = unknown.predict();
        // conservative envelope: observed |v| * (t1-t0) + entity size margin, but ONLY when caller
        // explicitly opts in via conservativeBoundsOver; motionOver stays UNKNOWN for CCD.
        AABB env = p.conservativeBoundsOver(50, 60);
        assertNotNull(env);
        double travel = 0.5 * 10; // |v| * dt (speed only, direction may change)
        assertTrue(env.maxX() - env.minX() >= 0.6 + 2 * travel - 1e-9,
                "envelope must cover worst-case travel in any direction");
    }

    @Test void timeUnitIsTicksAndConversionDocumented() {
        EntityObservation o = obs(7, 5, 5, 0.1, 0.0, 100, 140, 0.01);
        EntityPrediction p = o.predict();
        // velocity is blocks per TICK: 10 ticks at 0.1 blocks/tick = 1.0 blocks
        var at = p.transformAt(110);
        assertEquals(1.0, at.translation().x() - 5.0, 1e-9);
        // seconds conversion helper: tSeconds = tTicks / 20
        assertEquals(0.5, p.ticksToSeconds(10), 1e-12);
    }
}
