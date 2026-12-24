package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.ObservationResult;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P1-5: observation lifecycle and explicit outcome status.
 *  - removed entities are forgotten (retainOnly) so the history map cannot grow without bound;
 *  - dimension change clears history;
 *  - empty list is never overloaded to mean failure: NOT_INITIALIZED / FAILED / EXPIRED are
 *    distinct statuses with explicit safety semantics.
 */
class Phase26ObservationLifecycleTest {
    private static EntityMotionTracker tracker() {
        return new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
    }

    @Test void removedEntitiesAreForgotten() {
        EntityMotionTracker t = tracker();
        for (int i = 0; i < 5; i++) t.record(1, new Vector3(0, 64, 0), new Vector3(0.05, 0, 0));
        for (int i = 0; i < 5; i++) t.record(2, new Vector3(5, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(2, t.trackedEntities());
        // entity 2 removed: retainOnly keeps only entity 1
        t.retainOnly(java.util.Set.of(1L));
        assertEquals(1, t.trackedEntities());
        // history map stays bounded across many spawn/despawn cycles
        for (long id = 100; id < 1100; id++) {
            t.record(id, new Vector3(0, 64, 0), new Vector3(0.05, 0, 0));
            t.retainOnly(java.util.Set.of(1L));
        }
        assertEquals(1, t.trackedEntities(), "history map must not grow with churn");
        assertTrue(t.totalHistorySamples() <= 3, "retained entity keeps at most its window");
    }

    @Test void clearOnDimensionChangeResetsAllHistory() {
        EntityMotionTracker t = tracker();
        for (int i = 0; i < 5; i++) t.record(1, new Vector3(0, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(1, t.trackedEntities());
        t.clear();
        assertEquals(0, t.trackedEntities());
        assertEquals(0, t.totalHistorySamples());
        // after a clear the next observation cannot be classified from the old dimension's history
        var c = t.record(1, new Vector3(0, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, c.model(), "insufficient history after clear");
    }

    @Test void observationOutcomeStatusesAreDistinct() {
        ObservationResult no = ObservationResult.noEntities(10, 3);
        ObservationResult some = ObservationResult.withEntities(
                java.util.List.of(new io.geopath3d.runtime.EntityObservation(1, "zombie",
                        new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                        new Vector3(0, 64, 0), Vector3.ZERO, 10, "w", "overworld", 60, 0.0)),
                10, 3);
        ObservationResult notInit = ObservationResult.notInitialized();
        ObservationResult failed = ObservationResult.failed("io error");
        ObservationResult expired = ObservationResult.expired(10, 3, "stale");
        assertTrue(no.usableForPlanning());
        assertTrue(some.usableForPlanning());
        assertFalse(notInit.usableForPlanning());
        assertFalse(failed.usableForPlanning());
        assertFalse(expired.usableForPlanning());
        assertNotEquals(no.status(), failed.status());
        assertNotEquals(no.status(), notInit.status());
        assertNotEquals(no.status(), expired.status());
        // empty observations in a FAILED result must not be mistaken for "no entities"
        assertEquals(ObservationResult.Status.FAILED, failed.status());
        assertTrue(failed.observations().isEmpty());
    }

    @Test void trackerUnknownDoesNotReuseStaleConstantVelocity() {
        EntityMotionTracker t = tracker();
        for (int i = 0; i < 5; i++) t.record(1, new Vector3(i * 0.05, 64, 0), new Vector3(0.05, 0, 0));
        var good = t.record(1, new Vector3(0.25, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, good.model());
        // sudden jump in position -> UNKNOWN, and the classification itself is UNKNOWN (not old model)
        var bad = t.record(1, new Vector3(50, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, bad.model());
        // history was reset on the unexplained jump, so the next tick is still UNKNOWN
        var after = t.record(1, new Vector3(50.05, 64, 0), new Vector3(0.05, 0, 0));
        assertEquals(EntityMotionTracker.Model.UNKNOWN, after.model());
    }
}
