package io.geopath3d.api;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ProtocolVersionTest {
    @Test
    void versionConstantsAreConsistent() {
        assertEquals(1, ProtocolVersion.MAJOR);
        assertEquals(0, ProtocolVersion.MINOR);
        assertEquals("1.0", ProtocolVersion.VERSION);
        assertEquals("GeoPath3D-Protocol-Version", ProtocolVersion.MANIFEST_ATTRIBUTE);
    }

    @Test
    void compatibilityRequiresSameMajor() {
        assertTrue(ProtocolVersion.isCompatible(ProtocolVersion.MAJOR));
        assertFalse(ProtocolVersion.isCompatible(ProtocolVersion.MAJOR + 1));
        assertFalse(ProtocolVersion.isCompatible(ProtocolVersion.MAJOR - 1));
    }
}
