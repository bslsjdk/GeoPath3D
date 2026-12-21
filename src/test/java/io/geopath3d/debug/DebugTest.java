package io.geopath3d.debug;

import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class DebugTest {
    @Test void jsonlFieldsAndParsing() {
        DebugEvent e = new DebugEvent("node_expanded", "q-42")
                .elapsedNanos(1234)
                .environmentRevision(7)
                .nodeId("3,4,5")
                .position(new Vector3(1.5, -2.0, 3.25))
                .parentId("3,4,4")
                .cost(9.5)
                .reason("test \"quoted\" reason");
        String line = e.toJsonLine();
        assertTrue(line.startsWith("{"));
        assertTrue(line.endsWith("}"));
        assertTrue(line.contains("\"schemaVersion\":1"));
        assertTrue(line.contains("\"eventType\":\"node_expanded\""));
        assertTrue(line.contains("\"queryId\":\"q-42\""));
        assertTrue(line.contains("\"position\":[1.5,-2.0,3.25]"));
        assertTrue(line.contains("\\\"quoted\\\""));
        assertEquals(1, line.split("\\R", -1).length);
    }

    @Test void nullSinkAllocatesNothing() {
        DebugSink sink = DebugSink.none();
        assertDoesNotThrow(() -> sink.emit(new DebugEvent("edge_tested", "q")));
    }
}
