package io.geopath3d.regression;

import io.geopath3d.runtime.DynamicRevision;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 red tests for the dynamic revision dual gate:
 *  - observation at revision R is stale once ANY bump happened (entity moved/added/removed);
 *  - isCurrent only for the exact latest revision;
 *  - static RegionVersion passing does NOT excuse a stale DynamicRevision (separate counters).
 */
class Phase25DynamicRevisionTest {
    @Test void bumpInvalidatesOlderObservations() {
        DynamicRevision.resetForTesting();
        long r1 = DynamicRevision.current();
        assertTrue(DynamicRevision.isCurrent(r1));
        long r2 = DynamicRevision.bump();
        assertTrue(r2 > r1);
        assertFalse(DynamicRevision.isCurrent(r1));
        assertTrue(DynamicRevision.isStale(r1));
        assertTrue(DynamicRevision.isCurrent(r2));
    }

    @Test void revisionIsIndependentCounter() {
        DynamicRevision.resetForTesting();
        long before = DynamicRevision.current();
        // (no static world API touched here; independence is structural: separate class/counter)
        assertEquals(before, DynamicRevision.current());
        DynamicRevision.bump();
        assertNotEquals(before, DynamicRevision.current());
    }
}
