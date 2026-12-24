package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P0-3: adapter contract EntityObservation -> EntityPrediction -> DynamicObstacle.
 *  - absolute tick time axis (no re-basing, no offset);
 *  - stable entity IDs that never collide with static obstacle IDs;
 *  - world/dimension consistency (wrong world/dimension filtered out);
 *  - prediction window strictly enforced (never extrapolated);
 *  - UNKNOWN and EXPIRED never become static obstacles;
 *  - error bound enters actual CCD;
 *  - only immutable data crosses to the worker (no live MC objects).
 */
class Phase26DynamicAdapterTest {
    private static final double F = 64.0;

    private static EntityObservation obs(long id, String world, String dim, Vector3 pos, Vector3 vel,
                                         long obsTick, long validTo, double err) {
        return new EntityObservation(id, "zombie", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                pos, vel, obsTick, world, dim, validTo, err);
    }

    @Test void adapterPreservesAbsoluteTimeAxisAndWindow() {
        EntityObservation o = obs(5, "w1", "overworld", new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 100, 160, 0.02);
        DynamicObstacle ob = DynamicAdapter.obstacle(o);
        assertEquals(100, ob.validFrom(), 1e-9);
        assertEquals(160, ob.validTo(), 1e-9);
        // absolute tick t=130 -> nominal position x = 0 + 0.1*30 = 3.0 (NOT re-based to 0)
        assertEquals(3.0, ob.transformAt(130).translation().x(), 1e-12);
        assertEquals(3.0, ob.transformAt(130.0).translation().x(), 1e-12);
        // start of the segment at t0=130 is transformAt(130)
        MotionSegment seg = ob.motionOver(130, 140);
        assertEquals(3.0, seg.start().translation().x(), 1e-12);
        assertEquals(0.8, ob.maxErrorOver(130, 140), 1e-12); // error grows from obsTick 100
    }

    @Test void idsAreStableAndNeverCollideWithStaticIds() {
        EntityObservation a = obs(1, "w", "overworld", new Vector3(0, F, 0), Vector3.ZERO, 0, 60, 0);
        EntityObservation b = obs(2, "w", "overworld", new Vector3(5, F, 0), Vector3.ZERO, 0, 60, 0);
        DynamicObstacle oa = DynamicAdapter.obstacle(a);
        DynamicObstacle ob = DynamicAdapter.obstacle(b);
        assertNotEquals(oa.id(), ob.id());
        // repeated adaptation of the same observation keeps the same id
        assertEquals(oa.id(), DynamicAdapter.obstacle(a).id());
        // static obstacle ids are small/positive; dynamic ids live in a disjoint high namespace
        for (long staticId : new long[]{0, 1, 2, 100, 1000, 999_999, 1_000_000_000L}) {
            assertNotEquals(oa.id(), staticId, "dynamic id must not collide with static id " + staticId);
        }
        assertTrue(oa.id() < 0 || oa.id() >= DynamicAdapter.DYNAMIC_ID_BASE);
    }

    @Test void wrongWorldOrDimensionIsFilteredOut() {
        List<EntityObservation> all = List.of(
                obs(1, "w1", "overworld", new Vector3(0, F, 0), Vector3.ZERO, 0, 60, 0),
                obs(2, "w2", "overworld", new Vector3(0, F, 0), Vector3.ZERO, 0, 60, 0),
                obs(3, "w1", "the_nether", new Vector3(0, F, 0), Vector3.ZERO, 0, 60, 0));
        List<DynamicObstacle> adapted = DynamicAdapter.obstacles(all, "w1", "overworld", 0);
        assertEquals(1, adapted.size());
        assertEquals(DynamicAdapter.obstacleId(1), adapted.get(0).id());
    }

    @Test void unknownMotionNeverBecomesStatic() {
        EntityObservation u = EntityObservation.unknownMotion(9, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(3, F, 0), new Vector3(0, 0, 0), 0, "w", "overworld");
        DynamicObstacle ob = DynamicAdapter.obstacle(u);
        assertEquals(MotionSegment.Kind.UNKNOWN, ob.motionOver(0, 10).kind());
        assertTrue(Double.isNaN(ob.maxErrorOver(0, 10)));
        DynamicCollisionDetector det = new DynamicCollisionDetector();
        var r = det.sweep(new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(0, F, 0)), new Vector3(0.1, 0, 0), ob, 0, 10,
                ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "UNKNOWN must stay UNSUPPORTED, not static");
        assertFalse(ob.motionOver(0, 10).isConstantVelocity());
    }

    @Test void expiredObservationIsDroppedNotExtrapolated() {
        EntityObservation e = obs(5, "w", "overworld", new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, 60, 0.01);
        // querying at tick 70 is beyond the window: adapter must not extrapolate
        List<DynamicObstacle> adapted = DynamicAdapter.obstacles(List.of(e), "w", "overworld", 70);
        assertTrue(adapted.isEmpty(), "expired observation must be dropped, not turned into an obstacle");
        // and at tick 60 (inclusive end) it is still usable
        assertEquals(1, DynamicAdapter.obstacles(List.of(e), "w", "overworld", 60).size());
    }

    @Test void errorBoundEntersNarrowPhaseThroughAdapter() {
        // obstacle sits just off the corridor with big error that reaches into the player's path
        EntityObservation o = obs(5, "w", "overworld", new Vector3(3.0, F, 0.9), Vector3.ZERO, 0, 60, 0.08);
        DynamicObstacle ob = DynamicAdapter.obstacle(o);
        DynamicCollisionDetector det = new DynamicCollisionDetector();
        var agent = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        // at t=0 error=0 -> no collision (gap 0.6 - 0.6 = 0? obstacle z half 0.3 + agent 0.3 = 0.6; z=0.9 -> gap 0.3)
        var early = det.sweep(agent, Transform3D.translation(new Vector3(3.0, F, 0.0)), Vector3.ZERO,
                ob, 0, 1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(early.supported());
        assertFalse(early.collides(ContactPolicy.ALLOW_TOUCHING), "no error yet -> no collision");
        // at t=20 error=1.6 -> inflated box reaches the corridor
        var late = det.sweep(agent, Transform3D.translation(new Vector3(3.0, F, 0.0)), Vector3.ZERO,
                ob, 20, 21, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(late.supported());
        assertTrue(late.collides(ContactPolicy.ALLOW_TOUCHING), "error must inflate into the collision decision");
    }

    @Test void adapterOutputsAreIndependentOfMutableInput() {
        EntityObservation o = obs(5, "w", "overworld", new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, 60, 0);
        DynamicObstacle ob = DynamicAdapter.obstacle(o);
        // the adapter's data must not change when the original observation list is replaced
        List<EntityObservation> list = new java.util.ArrayList<>(List.of(o));
        List<DynamicObstacle> adapted = DynamicAdapter.obstacles(list, "w", "overworld", 0);
        list.clear();
        assertEquals(1, adapted.size());
        assertEquals(0.5, adapted.get(0).transformAt(5).translation().x(), 1e-12);
    }

    @Test void boundedAccelerationObservationKeepsQuadraticErrorInAdapter() {
        EntityObservation o = EntityObservation.boundedAcceleration(7, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(0, F, 0), new Vector3(0.1, 0, 0), 0, "w", "overworld", 80, 0.05, 0.01, 0.12);
        DynamicObstacle ob = DynamicAdapter.obstacle(o);
        double err = ob.maxErrorOver(0, 10);
        assertEquals(0.05 + 0.01 * 10 + 0.5 * 0.12 * 100, err, 1e-12);
        assertEquals(MotionSegment.Kind.CONSTANT_VELOCITY, ob.motionOver(0, 10).kind());
    }
}
