package io.geopath3d.regression;

import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.PlanScheduleGate;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P0-2: dynamic revision closure from coordinator to Fabric result/execution.
 * The coordinator gate already checks static RegionVersion AND dynamic revision; this test
 * pins the core-level contract that the Fabric wrapper must preserve (see the Fabric adapter
 * tests for the wrapping itself).
 */
class Phase27DynamicRevisionLoopTest {
    @Test void dynamicRevisionBumpsAreVisibleGlobally() {
        long before = DynamicRevision.current();
        long bumped = DynamicRevision.bump();
        assertTrue(bumped > before);
        assertEquals(bumped, DynamicRevision.current());
        assertFalse(DynamicRevision.isStale(bumped));
        assertTrue(DynamicRevision.isStale(before));
    }

    @Test void scheduleGateRejectsRevisionMismatch() {
        long planned = DynamicRevision.current();
        long current = DynamicRevision.bump();
        var v = PlanScheduleGate.validate(null, 0, planned, current, 3);
        assertFalse(v.accepted());
    }
}
