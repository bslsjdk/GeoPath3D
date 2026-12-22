package io.geopath3d.regression;

import io.geopath3d.runtime.ChunkInvalidationRules;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-18: block-change invalidation rules (old/new state, neighbors, chunk borders). */
class Phase18InvalidationTest {

    @Test void plainStoneInChunkInteriorAffectsOnlyItsOwnChunk() {
        boolean nb = ChunkInvalidationRules.needsNeighborhoodInvalidation(8, 64, 8,
                false, false, p -> false);
        assertFalse(nb, "interior plain change must not invalidate neighbors");
        int[][] chunks = ChunkInvalidationRules.affectedChunks(8, 8, nb);
        assertEquals(1, chunks.length);
        assertArrayEquals(new int[]{0, 0}, chunks[0]);
    }

    @Test void newOrOldConnectingBlockInvalidatesNeighborhood() {
        assertTrue(ChunkInvalidationRules.needsNeighborhoodInvalidation(8, 64, 8, false, true, p -> false),
                "new connecting block (fence placed) needs neighborhood");
        assertTrue(ChunkInvalidationRules.needsNeighborhoodInvalidation(8, 64, 8, true, false, p -> false),
                "old connecting block (fence broken) needs neighborhood");
        assertEquals(9, ChunkInvalidationRules.affectedChunks(8, 8, true).length);
    }

    @Test void neighborOfConnectingBlockInvalidatesNeighborhood() {
        // placing stone next to an existing fence can change the fence's arm
        boolean nb = ChunkInvalidationRules.needsNeighborhoodInvalidation(8, 64, 8,
                false, false, p -> p.x() == 9 && p.y() == 64 && p.z() == 8);
        assertTrue(nb, "change adjacent to a connecting block must invalidate neighborhood");
    }

    @Test void chunkBorderChangeInvalidatesNeighborhood() {
        assertTrue(ChunkInvalidationRules.needsNeighborhoodInvalidation(15, 64, 8, false, false, p -> false),
                "block on chunk border may be a neighbor across the chunk boundary");
        assertTrue(ChunkInvalidationRules.needsNeighborhoodInvalidation(8, 64, 0, false, false, p -> false));
    }
}
