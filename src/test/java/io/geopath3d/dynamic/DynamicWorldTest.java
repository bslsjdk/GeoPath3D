package io.geopath3d.dynamic;

import io.geopath3d.environment.*;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.*;

class DynamicWorldTest {
    private static final AABB WORLD = AABB.of(-10, -10, -10, 10, 10, 10);
    private static CollisionObject box(long id, double x) {
        return new CollisionObject(id, new BoxShape(AABB.of(x, 0, 0, x + 1, 1, 1)), Transform3D.IDENTITY);
    }

    @Test void snapshotRevisionImmutable() {
        DynamicWorld world = new DynamicWorld(WORLD, List.of(box(1, 0)));
        EnvironmentSnapshot s1 = world.current();
        assertEquals(1, s1.revision());
        assertEquals(1, s1.objectCount());
        world.put(box(2, 3));
        EnvironmentSnapshot s2 = world.current();
        assertEquals(2, s2.revision());
        assertEquals(2, s2.objectCount());
        // old snapshot unchanged
        assertEquals(1, s1.objectCount());
        assertNull(s1.object(2));
        world.remove(1);
        assertEquals(3, world.current().revision());
        assertEquals(1, world.current().objectCount());
    }

    @Test void replaceAllBumpsRevision() {
        DynamicWorld world = new DynamicWorld(WORLD, List.of(box(1, 0)));
        world.replaceAll(List.of(box(5, 1), box(6, 2)));
        EnvironmentSnapshot s = world.current();
        assertEquals(2, s.revision());
        assertEquals(2, s.objectCount());
        assertNull(s.object(1));
        assertNotNull(s.object(5));
    }

    @Test void concurrentReadersSeeConsistentSnapshots() throws Exception {
        DynamicWorld world = new DynamicWorld(WORLD, List.of(box(1, 0)));
        AtomicReference<Throwable> error = new AtomicReference<>();
        CountDownLatch start = new CountDownLatch(1);
        Thread writer = new Thread(() -> {
            try { start.await(); } catch (InterruptedException e) { return; }
            for (int i = 0; i < 200; i++) world.put(box(100 + i, (i % 8)));
        });
        Thread reader = new Thread(() -> {
            try { start.await(); } catch (InterruptedException e) { return; }
            for (int i = 0; i < 2000; i++) {
                EnvironmentSnapshot s = world.current();
                // immutable snapshot: object count and revision must stay stable while reading
                int n = s.objectCount();
                long rev = s.revision();
                if (s.objectCount() != n || s.revision() != rev) error.set(new AssertionError("torn snapshot"));
            }
        });
        writer.start(); reader.start(); start.countDown();
        writer.join(); reader.join();
        assertNull(error.get());
    }
}
