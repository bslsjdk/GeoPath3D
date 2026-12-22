package io.geopath3d.regression;

import io.geopath3d.runtime.InputShaping;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-20 section 5: input shaping keeps vanilla SlowDown semantics and preserves pitch. */
class Phase20InputTest {
    @Test void slowDownScalesBaseValueOnceNotCompounded() {
        float base = 1.0f;
        float first = InputShaping.shape(base, true, 0.3f);
        assertEquals(0.3f, first, 1e-6f);
        // vanilla recomputes from the key each tick, so a second slow tick is still 0.3
        float second = InputShaping.shape(base, true, 0.3f);
        assertEquals(0.3f, second, 1e-6f, "must not decay exponentially");
        // slow then normal returns to the base value immediately
        assertEquals(1.0f, InputShaping.shape(base, false, 0.3f), 1e-6f);
    }

    @Test void shapingClampsAndRejectsInvalidFactor() {
        assertEquals(1.0f, InputShaping.shape(2.5f, false, 1f), 1e-6f);
        assertEquals(-1.0f, InputShaping.shape(-2.5f, false, 1f), 1e-6f);
        assertEquals(0f, InputShaping.shape(Float.NaN, false, 1f));
        assertEquals(0.5f, InputShaping.shape(0.5f, true, 1f), 1e-6f);
        assertEquals(0f, InputShaping.shape(0.5f, true, 0f), 1e-6f);
        assertThrows(IllegalArgumentException.class, () -> InputShaping.shape(1f, true, 1.5f));
        assertThrows(IllegalArgumentException.class, () -> InputShaping.shape(1f, true, -0.1f));
        assertThrows(IllegalArgumentException.class, () -> InputShaping.shape(1f, true, Float.NaN));
    }

    @Test void yawDeltaWrapsAround() {
        assertEquals(10f, InputShaping.yawDelta(350f, 0f), 1e-4f);
        assertEquals(-10f, InputShaping.yawDelta(0f, 350f), 1e-4f);
        assertEquals(0f, InputShaping.yawDelta(10f, 370f), 1e-4f);
        assertEquals(180f, InputShaping.yawDelta(0f, 180f), 1e-4f);
        assertEquals(180f, InputShaping.yawDelta(0f, -180f), 1e-4f);
    }

    @Test void manualViewChangeDetectsYawAndPitchButNotSmallNoise() {
        assertFalse(InputShaping.isManualViewChange(90f, 0f, 92f, 0f, 3f));
        assertTrue(InputShaping.isManualViewChange(90f, 0f, 100f, 0f, 3f));
        assertTrue(InputShaping.isManualViewChange(90f, 0f, 90f, 25f, 3f), "player looked up/down");
        assertFalse(InputShaping.isManualViewChange(Float.NaN, Float.NaN, 90f, 0f, 3f),
                "before first steering there is no applied view to compare");
        // no pitch reset: pitch 0 applied, current pitch 0 is not a takeover
        assertFalse(InputShaping.isManualViewChange(0f, 0f, 0f, 0f, 3f));
    }
}
