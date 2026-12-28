package io.geopath3d.regression;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.EntityPrediction;
import org.junit.jupiter.api.Test;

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
}
