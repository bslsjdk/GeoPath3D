package io.geopath3d.regression;

import io.geopath3d.runtime.SessionIsolationGate;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-29: tests proving session isolation and determinism checks catch contamination.
 */
class Phase29IsolationGateTest {
    @Test void cleanRestoredWorldPasses() {
        var v = SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(0, 0, true, true));
        assertTrue(v.isolated(), v.reason());
    }

    @Test void leftoverEntitiesBlocksOrPlayerPositionFailIsolation() {
        assertFalse(SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(2, 0, true, true)).isolated(),
                "leftover mobs from previous scenario must fail isolation");
        assertFalse(SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(0, 12, true, true)).isolated(),
                "leftover blocks must fail isolation");
        assertFalse(SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(0, 0, false, true)).isolated(),
                "player not reset to template spawn must fail isolation");
        assertFalse(SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(0, 0, true, false)).isolated(),
                "held input keys must fail isolation");
    }

    @Test void deterministicResultsRequireIdenticalScenarioVerdicts() {
        List<String> a = List.of("flat_walk=true", "stairs=true");
        assertTrue(SessionIsolationGate.checkDeterministicResults(a, List.copyOf(a)).isolated());
        assertFalse(SessionIsolationGate.checkDeterministicResults(a, List.of("flat_walk=true", "stairs=false")).isolated());
        assertFalse(SessionIsolationGate.checkDeterministicResults(a, List.of("flat_walk=true")).isolated());
        assertFalse(SessionIsolationGate.checkDeterministicResults(List.of(), List.of()).isolated());
    }
}
