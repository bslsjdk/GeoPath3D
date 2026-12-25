package io.geopath3d.regression;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-28: verifies the allocation-free BoxShape.worldBounds and cached CollisionObject
 * bounds produce EXACTLY the same AABB as the corner-by-corner formula for random rotations
 * and translations, and preserves CollisionObject record-style equality semantics.
 */
class Phase28BoundsAllocationTest {
    private static AABB referenceWorldBounds(AABB box, Transform3D t) {
        double minX = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY, minZ = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY, maxZ = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < 8; i++) {
            Vector3 c = new Vector3((i & 1) == 0 ? box.minX() : box.maxX(),
                    (i & 2) == 0 ? box.minY() : box.maxY(), (i & 4) == 0 ? box.minZ() : box.maxZ());
            Vector3 w = t.rotation().rotate(c).add(t.translation());
            minX = Math.min(minX, w.x()); minY = Math.min(minY, w.y()); minZ = Math.min(minZ, w.z());
            maxX = Math.max(maxX, w.x()); maxY = Math.max(maxY, w.y()); maxZ = Math.max(maxZ, w.z());
        }
        return AABB.of(minX, minY, minZ, maxX, maxY, maxZ);
    }

    @Test void randomRotationsAndTranslationsMatchReference() {
        Random rnd = new Random(20261225L);
        BoxShape shape = new BoxShape(AABB.of(-1.2, 0, -0.6, 1.3, 1.8, 0.9));
        for (int i = 0; i < 5000; i++) {
            Quaternion q = new Quaternion(rnd.nextGaussian(), rnd.nextGaussian(),
                    rnd.nextGaussian(), rnd.nextGaussian()).normalize();
            Transform3D t = new Transform3D(q, new Vector3(rnd.nextDouble() * 20, rnd.nextDouble() * 20, rnd.nextDouble() * 20));
            AABB exp = referenceWorldBounds(shape.box(), t);
            AABB got = shape.worldBounds(t);
            assertEquals(0, Math.abs(exp.minX() - got.minX()), 1e-12);
            assertEquals(0, Math.abs(exp.minY() - got.minY()), 1e-12);
            assertEquals(0, Math.abs(exp.minZ() - got.minZ()), 1e-12);
            assertEquals(0, Math.abs(exp.maxX() - got.maxX()), 1e-12);
            assertEquals(0, Math.abs(exp.maxY() - got.maxY()), 1e-12);
            assertEquals(0, Math.abs(exp.maxZ() - got.maxZ()), 1e-12);
        }
    }

    @Test void cachedCollisionObjectBoundsConsistentAndValueSemanticsPreserved() {
        BoxShape s1 = new BoxShape(AABB.of(0, 0, 0, 2, 2, 2));
        BoxShape s2 = new BoxShape(AABB.of(0, 0, 0, 2, 2, 2));
        CollisionObject a = new CollisionObject(7, s1, Transform3D.translation(1, 2, 3));
        CollisionObject b = new CollisionObject(7, s1, Transform3D.translation(1, 2, 3));
        assertEquals(a, b, "value equality preserved");
        assertEquals(a.hashCode(), b.hashCode());
        assertEquals(7, a.id());
        assertEquals(s1, a.shape());
        assertEquals(a.worldBounds(), a.worldBounds(), "cached call returns consistent bounds");
        assertTrue(a.worldBounds().intersects(AABB.of(1.5, 2.5, 3.5, 2, 3, 4)));
    }
}
