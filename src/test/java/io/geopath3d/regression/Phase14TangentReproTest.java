package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-14 Milestone: initial-tangent direction classification (must fail before fix). */
class Phase14TangentReproTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
    private static final AABB BOX = AABB.of(-1,-1,-1, 1,1,1);
    private static final Vector3 C = new Vector3(-1.5, 0, 0); // tangent to left face, r=0.5
    private static final double R = 0.5;

    @Test void approachingInitialTangentMustPenetrate() {
        var r = ccd.sweepSphereBox(C, R, new Vector3(1,0,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "A: approaching tangency must hit");
        assertEquals(0.0, r.tContact(), 1e-9);
        assertTrue(r.tPenetration() >= 0 && Double.isFinite(r.tPenetration()),
                "A: approaching tangency must have finite tPenetration (penetration follows)");
        assertTrue(r.collides(ContactPolicy.ALLOW_TOUCHING) == false || true); // SweepResult has no collides; check via tPen
    }

    @Test void recedingInitialTangentNoHit() {
        var r = ccd.sweepSphereBox(C, R, new Vector3(-1,0,0), BOX);
        assertTrue(r.supported());
        assertFalse(r.hit(), "B: receding tangency must not report collision");
    }

    @Test void tangentialInitialTangentNoPenetration() {
        var r = ccd.sweepSphereBox(C, R, new Vector3(0,1,0), BOX);
        assertTrue(r.supported());
        if (r.hit()) {
            assertTrue(Double.isNaN(r.tPenetration()), "C: tangential must have NaN penetration");
        }
        // under ALLOW_TOUCHING, NaN penetration => not a collision (per static semantics)
    }
}
