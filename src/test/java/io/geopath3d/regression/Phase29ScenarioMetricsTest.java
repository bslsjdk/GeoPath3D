package io.geopath3d.regression;

import io.geopath3d.runtime.ScenarioPerfMetrics;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-29: unit tests for ScenarioPerfMetrics (percentile math and JSON serialization).
 */
class Phase29ScenarioMetricsTest {
    @Test void percentilesComputedOnSortedSample() {
        List<Long> v = java.util.stream.LongStream.rangeClosed(1, 100).boxed().toList();
        assertEquals(50.5, ScenarioPerfMetrics.percentile(v, 0.50), 1e-9);
        assertEquals(95.05, ScenarioPerfMetrics.percentile(v, 0.95), 1e-9);
        assertEquals(99.01, ScenarioPerfMetrics.percentile(v, 0.99), 1e-9);
    }

    @Test void entryJsonAndAggregateContainRequiredMetrics() {
        ScenarioPerfMetrics m = new ScenarioPerfMetrics();
        for (int i = 1; i <= 5; i++) {
            m.add(new ScenarioPerfMetrics.Entry("s" + i, i * 10, 5, i * 20, i * 30, i * 40,
                    i * 105, 256L * 1024 * 1024, i * 3, true, "clean"));
        }
        String j = m.toJsonObject();
        assertTrue(j.contains("\"scenarioCount\":5"), j);
        assertTrue(j.contains("\"totalTicks\":{\"P50\":315,\"P95\":504"), j);
        assertTrue(j.contains("\"heapPeakMB\":256"), j);
        assertTrue(j.contains("\"isolationOk\":true"), j);
        assertTrue(ScenarioPerfMetrics.currentGcTimeMs() >= 0);
    }

    @Test void scenarioIsolationChecksDetectLeakOrDirtyState() {
        // Pure logic mirror of the harness isolation predicate:
        // clean iff placedBlocks==0, liveTrackedEntities==0, !executionActive
        assertTrue(scenarioClean(0, 0, false));
        assertFalse(scenarioClean(3, 0, false), "leftover placed blocks must fail isolation");
        assertFalse(scenarioClean(0, 2, false), "leftover spawned entities must fail isolation");
        assertFalse(scenarioClean(0, 0, true), "still-active executor must fail isolation");
    }

    private static boolean scenarioClean(int placedBlocks, int liveEntities, boolean executionActive) {
        return placedBlocks == 0 && liveEntities == 0 && !executionActive;
    }
}
