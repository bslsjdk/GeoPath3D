package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-15 Milestone A: reproduce high-dynamic-range / discriminant / partition defects. */
class Phase15NumericReproTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
    private static final AABB BOX = AABB.of(-1,-1,-1,1,1,1);

    /** Case A: initial tangency, extreme velocity toward box. */
    @Test void caseAExtremeVelocityApproaching() {
        var r = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(1e200,0,0), BOX);
        assertTrue(r.supported(), "case A must give a definite result, not UNSUPPORTED: " + r.reason());
        assertTrue(r.hit());
        assertEquals(0.0, r.tContact(), 1e-12);
        assertTrue(Double.isFinite(r.tPenetration()),
                "approaching at 1e200 must not be classified as pure tangency (NaN penetration)");
        assertTrue(r.collides(ContactPolicy.ALLOW_TOUCHING));
    }

    /** Case A scale consistency: same direction across magnitudes. */
    @Test void caseAScaleConsistency() {
        for (double s : new double[]{1e-200, 1e-150, 1, 1e150, 1e200}) {
            var r = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(s,0,0), BOX);
            assertTrue(r.supported(), "scale "+s+" must give a definite result: " + r.reason());
            assertTrue(r.hit(), "scale "+s+" must hit");
            assertTrue(Double.isFinite(r.tPenetration()),
                    "scale "+s+" approaching must be penetration, not tangency");
        }
    }

    /** Case B: separated motion; near-zero discriminant must not be treated as a double root. */
    @Test void caseBSeparatedNearZeroDiscriminant() {
        for (ContactPolicy p : ContactPolicy.values()) {
            var r = ccd.sweepSphereBox(new Vector3(-3,0,-3), 0.5, new Vector3(2e7,0,-2e7), BOX);
            assertTrue(r.supported(), "case B must give a definite result: " + r.reason());
            assertFalse(r.collides(p), "case B is separated; must not collide under "+p);
        }
    }

    /** Case C: very narrow partition; contact 1.25e-13, penetration until 8.75e-13. */
    @Test void caseCNarrowPartition() {
        var r = ccd.sweepSphereBox(new Vector3(-2,0,0), 0.5, new Vector3(4e12,0,0), BOX);
        assertTrue(r.supported(), "case C must give a definite result: " + r.reason());
        assertTrue(r.hit(), "case C must hit");
        assertEquals(1.25e-13, r.tContact(), 1e-20, "first contact t");
        assertTrue(Double.isFinite(r.tPenetration()), "real penetration must have finite tPenetration");
        // tPenetration = first time penetration exceeds tolerance (entry), within (1.25e-13, 8.75e-13)
        assertTrue(r.tPenetration() >= 1.25e-13 - 1e-26 && r.tPenetration() <= 8.75e-13 + 1e-26,
                "tPenetration must lie in the penetration interval, got " + r.tPenetration());
        assertTrue(r.collides(ContactPolicy.ALLOW_TOUCHING));
    }
}
