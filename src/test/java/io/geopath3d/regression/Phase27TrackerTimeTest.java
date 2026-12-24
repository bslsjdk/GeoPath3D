package io.geopath3d.regression;

import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityMotionTracker;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P0-3 red tests: EntityMotionTracker must use the REAL sampling interval (observed
 * tick) and a PROVEN conservative acceleration bound, not the historical maximum delta.
 *
 * Phase 26 bug: maxDelta over history was used as the prediction acceleration bound, so a
 * history with 0.02 change would claim future acceleration <= 0.02 even when the configured
 * allowed bound is 0.12. Also record() had no tick, so skipped/repeated sampling could not be
 * distinguished.
 */
class Phase27TrackerTimeTest {
    private static EntityMotionTracker tracker() {
        return new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
    }

    @Test void consecutiveTicksUsesRealInterval() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 5; i++) c = t.record(1, i, new Vector3(0.05 * i, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(), c.reason());
    }

    @Test void skippedTicksDivideByRealDt() {
        EntityMotionTracker t = tracker();
        // velocity changes 0.04 over 5 ticks -> 0.008/tick, well below the bound; with the old
        // code this was treated as a one-tick delta (0.04)
        EntityMotionTracker.Classification c = null;
        c = t.record(1, 0, new Vector3(0, 64, 0), new Vector3(0.05, 0, 0));
        c = t.record(1, 5, new Vector3(0.25, 64, 0), new Vector3(0.09, 0, 0));
        c = t.record(1, 10, new Vector3(0.65, 64, 0), new Vector3(0.13, 0, 0));
        assertNotEquals(EntityMotionTracker.Model.UNKNOWN, c.model(),
                "a 0.008/tick acceleration must not be treated as a 0.04 one-tick jump");
        assertEquals(EntityMotionTracker.Model.BOUNDED_ACCELERATION, c.model());
        // observed acceleration per tick must be ~0.008
        assertEquals(0.008, c.observedAccel(), 1e-9);
    }

    @Test void repeatedSameTickSampleDoesNotCorruptHistory() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 4; i++) c = t.record(1, i, new Vector3(0.05 * i, 64, 0), new Vector3(0.05, 0, 0));
        var before = c;
        c = t.record(1, 4, new Vector3(0.2, 64, 0), new Vector3(0.05, 0, 0)); // duplicate tick
        assertEquals(before.model(), c.model(), "same-tick duplicate must not degrade the model");
        c = t.record(1, 4, new Vector3(0.2, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(before.model(), c.model());
    }

    @Test void accelerationBoundIsConfiguredBoundNotHistoricalMax() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        // history with a tiny velocity change (0.01/tick) then a step to the configured max
        for (int i = 0; i < 4; i++) c = t.record(1, i, new Vector3(0.05 * i, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model());
        // next tick: acceleration jumps to the configured bound 0.12 (allowed)
        c = t.record(1, 4, new Vector3(0.25, 64, 0), new Vector3(0.17, 0, 0));
        assertNotEquals(EntityMotionTracker.Model.UNKNOWN, c.model(),
                "an acceleration at the configured bound must be representable, not rejected");
        if (c.model() == EntityMotionTracker.Model.BOUNDED_ACCELERATION) {
            assertEquals(0.12, c.accelBound(), 1e-12,
                    "prediction must use the PROVEN configured bound, not the smaller history max");
        }
    }

    @Test void positionResidualMismatchDegradesModel() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 4; i++) c = t.record(1, i, new Vector3(0.05 * i, 64, 0), new Vector3(0.05, 0, 0));
        // position moves 0.5 in one tick while velocity says 0.05: residual 0.45 >> error
        c = t.record(1, 4, new Vector3(0.2 + 0.5, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c.model(),
                "position inconsistent with velocity must not stay constant velocity");
    }

    @Test void smallTeleportUnderThreeBlocksIsUnknown() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 4; i++) c = t.record(1, i, new Vector3(0.05 * i, 64, 0), new Vector3(0.05, 0, 0));
        c = t.record(1, 4, new Vector3(0.2 + 2.5, 64, 0), new Vector3(0.05, 0, 0)); // 2.5 < 3.0 teleportDistance
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c.model(),
                "a 2.5-block teleport is still unexplained; must not pass the 3-block guard as velocity");
    }

    @Test void gradualTurnBecomesUnknownOrBoundedAcceleration() {
        EntityMotionTracker t = tracker();
        EntityMotionTracker.Classification c = null;
        for (int i = 0; i < 5; i++) {
            double ang = i * 0.15;
            Vector3 v = new Vector3(Math.cos(ang) * 0.1, 0, Math.sin(ang) * 0.1);
            c = t.record(1, i, new Vector3(0.1 * i, 64, 0.1 * i), v);
        }
        assertNotEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(),
                "a gradual direction change is not strict constant velocity");
    }
}
