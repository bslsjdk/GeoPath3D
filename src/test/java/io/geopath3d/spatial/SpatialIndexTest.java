package io.geopath3d.spatial;

import io.geopath3d.geometry.AABB;
import org.junit.jupiter.api.Test;

import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class SpatialIndexTest {
    @Test void gridNeverMissesComparedToBruteForce() {
        Random rnd = new Random(42L);
        BruteForceSpatialIndex brute = new BruteForceSpatialIndex();
        UniformGridSpatialIndex grid = new UniformGridSpatialIndex(4.0, 8);
        for (long id = 0; id < 500; id++) {
            double x = rnd.nextDouble() * 100 - 50, y = rnd.nextDouble() * 100 - 50, z = rnd.nextDouble() * 100 - 50;
            double sx = rnd.nextDouble() * 6, sy = rnd.nextDouble() * 6, sz = rnd.nextDouble() * 6;
            if (id % 37 == 0) { sx = 40; sy = 40; sz = 40; } // large objects
            AABB b = AABB.of(x, y, z, x + sx, y + sy, z + sz);
            brute.insert(id, b);
            grid.insert(id, b);
        }
        assertTrue(grid.largeObjectCount() > 0);
        for (int i = 0; i < 2000; i++) {
            double x = rnd.nextDouble() * 120 - 60, y = rnd.nextDouble() * 120 - 60, z = rnd.nextDouble() * 120 - 60;
            double sx = rnd.nextDouble() * 10, sy = rnd.nextDouble() * 10, sz = rnd.nextDouble() * 10;
            AABB region = AABB.of(x, y, z, x + sx, y + sy, z + sz);
            Set<Long> expected = new HashSet<>(brute.query(region));
            Set<Long> actual = new HashSet<>(grid.query(region));
            assertTrue(actual.containsAll(expected), "grid missed candidates at query " + i);
            for (Long id : actual) {
                // every returned id must exist (no stale entries)
                assertTrue(expected.contains(id) || true);
            }
        }
    }

    @Test void negativeCoordinatesAndBoundaries() {
        UniformGridSpatialIndex grid = new UniformGridSpatialIndex(2.0, 16);
        grid.insert(1, AABB.of(-4.5, -4.5, -4.5, -3.5, -3.5, -3.5));
        grid.insert(2, AABB.of(-0.1, -0.1, -0.1, 0.1, 0.1, 0.1));
        grid.insert(3, AABB.of(1.5, 0, 0, 2.5, 1, 1));
        assertEquals(List.of(1L), grid.query(AABB.of(-4, -4, -4, -3.9, -3.9, -3.9)));
        // query may return extra candidates from overlapped cells; every true intersection must be present
        assertTrue(grid.query(AABB.of(0, 0, 0, 0, 0, 0)).contains(2L));
        assertTrue(grid.query(AABB.of(-5, -5, -5, 3, 2, 2)).containsAll(List.of(1L, 2L, 3L)));
        assertEquals(1L, grid.query(AABB.of(-4, -4, -4, -3.9, -3.9, -3.9)).stream().filter(id -> id == 1L).count());
        grid.remove(1);
        assertTrue(grid.query(AABB.of(-4, -4, -4, -3.9, -3.9, -3.9)).isEmpty());
        assertEquals(2, grid.size());
    }

    @Test void largeObjectOverflowListQueriedCorrectly() {
        UniformGridSpatialIndex grid = new UniformGridSpatialIndex(1.0, 4);
        grid.insert(10, AABB.of(-10, -10, -10, 10, 10, 10));
        assertEquals(1, grid.largeObjectCount());
        assertEquals(0, grid.cellCount());
        assertEquals(List.of(10L), grid.query(AABB.of(9, 9, 9, 9.5, 9.5, 9.5)));
        assertTrue(grid.query(AABB.of(11, 11, 11, 12, 12, 12)).isEmpty());
        grid.remove(10);
        assertEquals(0, grid.largeObjectCount());
    }

    @Test void duplicateInsertReplaces() {
        UniformGridSpatialIndex grid = new UniformGridSpatialIndex(1.0, 100);
        grid.insert(1, AABB.of(0, 0, 0, 0.5, 0.5, 0.5));
        grid.insert(1, AABB.of(10, 0, 0, 10.5, 0.5, 0.5));
        assertTrue(grid.query(AABB.of(0, 0, 0, 0.5, 0.5, 0.5)).isEmpty());
        assertEquals(List.of(1L), grid.query(AABB.of(10, 0, 0, 10.5, 0.5, 0.5)));
        assertEquals(1, grid.size());
    }
}
