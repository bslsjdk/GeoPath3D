package io.geopath3d.regression;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-44 red test: the UNKNOWN-motion conservative envelope is anchored at the observation
 * instant, so its worst-case travel radius must grow with (queryEnd - observedTick), not with
 * the width of the queried interval. A delayed query [t0,t1] with t0 > observedTick used to
 * under-approximate the envelope (radius |v|*(t1-t0)), and beyond the validity window it
 * collapsed to the observation position entirely. This is a broad-phase pruning bound; an
 * under-approximation can silently prune an UNKNOWN entity that could be inside the path.
 */
class Phase44DynamicPredictionRecoveryTest {
    private static final double F = 64.0;

    @Test
    void delayedUnknownEnvelopeCoversTravelFromObservation() {
        EntityObservation unknown = EntityObservation.unknownMotion(9, "creeper",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(10.0, F, 10.0), new Vector3(1.0, 0.0, 0.0),
                100, "world-A", "overworld"); // validTo = 120
        EntityPrediction p = unknown.predict();
        double speed = 1.0;
        double worstTravel = speed * (120 - 100);
        AABB delayed = p.conservativeBoundsOver(110, 120);
        assertTrue(delayed.maxX() >= 10.0 + worstTravel + 0.3 - 1e-9,
                "delayed UNKNOWN envelope must cover worst-case travel from observation: maxX="
                        + delayed.maxX() + " expected >= " + (10.0 + worstTravel + 0.3));
        assertTrue(delayed.minX() <= 10.0 - worstTravel - 0.3 + 1e-9,
                "delayed UNKNOWN envelope must be symmetric around observed position: minX="
                        + delayed.minX());
        assertTrue(delayed.minY() <= F - worstTravel + 1e-9,
                "worst-case travel in ANY direction includes vertical: minY=" + delayed.minY());

        DynamicObstacle adapted = DynamicAdapter.obstacle(unknown);
        AABB adaptedBounds = adapted.boundsOver(110, 120);
        assertTrue(adaptedBounds.maxX() >= 10.0 + worstTravel + 0.3 - 1e-9,
                "adapted obstacle boundsOver must stay conservative for delayed windows: maxX="
                        + adaptedBounds.maxX());
    }

    @Test
    void negativeOrInfiniteObservationErrorRateIsRejected() {
        var shape = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        var pos = new Vector3(0.0, F, 0.0);
        var vel = new Vector3(0, 0, 0);
        assertThrows(IllegalArgumentException.class, () -> new EntityObservation(1, "zombie", shape,
                pos, vel, 0, "w", "overworld", 20, -0.1),
                "negative error rate would make the error envelope shrink below zero");
        assertThrows(IllegalArgumentException.class, () -> new EntityObservation(1, "zombie", shape,
                pos, vel, 0, "w", "overworld", 20, Double.POSITIVE_INFINITY),
                "infinite error rate is not a finite bound nor the NaN UNKNOWN marker");
        assertThrows(IllegalArgumentException.class, () -> new EntityObservation(1, "zombie", shape,
                pos, vel, 0, "w", "overworld", 20, Double.NEGATIVE_INFINITY));
        // NaN remains the UNKNOWN marker and must stay accepted.
        EntityObservation unknown = new EntityObservation(1, "zombie", shape, pos, vel, 0,
                "w", "overworld", 20, Double.NaN);
        assertEquals("UNKNOWN", unknown.motionCapability());
    }
}
