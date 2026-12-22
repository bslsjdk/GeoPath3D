package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-13: deterministic geometric events + adversarial cases for analytic Sphere-AABB CCD. */
class Phase13AnalyticCcdTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
    private static final AABB BOX = AABB.of(-1,-1,-1, 1,1,1);

    private static boolean collides(SweepResult r, ContactPolicy p) {
        return r.supported() && r.hit() && (r.tPenetration() > 0 || r.initialOverlap()
                || (p == ContactPolicy.TOUCHING_IS_COLLISION && r.hit()));
    }

    @Test void faceApproachBothPolicies() {
        // centre (-3,0,0) moving +X by 6 over t in [0,1]: reaches x=-1 at t=1/3, enters face
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(6,0,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "face approach must hit");
        assertTrue(collides(r, ContactPolicy.ALLOW_TOUCHING));
        assertEquals(0.25, r.tContact(), 1e-6); // centre reaches x=-1.5, gap=r=0.5
    }

    @Test void tangentAlongFaceNoPenetration() {
        // centre y=1.5 (box top y=1, r=0.5) moving +X across the top: exactly tangent
        var r = ccd.sweepSphereBox(new Vector3(-3,1.5,0), 0.5, new Vector3(6,0,0), BOX);
        assertTrue(r.supported());
        if (r.hit()) {
            assertTrue(Double.isNaN(r.tPenetration()), "pure tangency must have NaN penetration");
            assertFalse(collides(r, ContactPolicy.ALLOW_TOUCHING), "tangency not collision under ALLOW_TOUCHING");
            assertTrue(collides(r, ContactPolicy.TOUCHING_IS_COLLISION));
        }
    }

    @Test void faceTangencyTouchingPoint() {
        // centre approaches face x=-1, stops exactly at x=-1.5 (touch) at t=1
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(1.5,0,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "endpoint tangency must be reported as contact");
        assertEquals(1.0, r.tContact(), 1e-6);
    }

    @Test void edgeApproach() {
        // aim at edge (x=1,y=1): centre (-3,-3,0) to (3,3,0) passes through corner region
        var r = ccd.sweepSphereBox(new Vector3(-2,-2,0), 0.4, new Vector3(4,4,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "edge/corner approach must hit");
    }

    @Test void cornerApproach() {
        var r = ccd.sweepSphereBox(new Vector3(-3,-3,-3), 0.5, new Vector3(6,6,6), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "corner approach must hit");
    }

    @Test void initialOverlap() {
        var r = ccd.sweepSphereBox(new Vector3(0,0,0), 0.5, new Vector3(1,0,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.initialOverlap());
        assertTrue(collides(r, ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void zeroRadiusAndZeroVelocity() {
        var r0 = ccd.sweepSphereBox(new Vector3(-3,0,0), 0, new Vector3(6,0,0), BOX);
        assertTrue(r0.supported());
        // zero radius point sweeping through box hits face at x=-1 => t=1/3
        assertTrue(r0.hit());
        var rv = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, Vector3.ZERO, BOX);
        assertTrue(rv.supported());
        assertFalse(rv.hit());
    }

    @Test void farStartLongTranslationNoMiss() {
        // Phase12 failure mode: far start, long translation, tiny sphere crossing a corner
        var r = ccd.sweepSphereBox(new Vector3(-1000,-1000,-1000), 0.3,
                new Vector3(2000,2000,2000), BOX);
        assertTrue(r.supported());
        assertTrue(r.hit(), "long translation must not miss short penetration");
    }

    @Test void extremelyShortPenetrationInterval() {
        // grazing near top face: passes just inside by 1e-4, short penetration near mid window
        double r = 0.5, y = 1.0 + r - 1e-4; // 1e-4 inside
        var res = ccd.sweepSphereBox(new Vector3(-3,y,0), r, new Vector3(6,0,0), BOX);
        assertTrue(res.supported());
        assertTrue(res.hit(), "1e-4 penetration must be detected");
    }

    @Test void negativeCoordsAndDegenerateAxis() {
        AABB flat = AABB.of(-2,-2,0, 2,2,0); // z axis zero length
        var r = ccd.sweepSphereBox(new Vector3(-4,0,0.2), 0.3, new Vector3(8,0,0), flat);
        assertTrue(r.supported());
        assertTrue(r.hit(), "degenerate axis AABB must still be hit");
    }

    @Test void endpointAfterBoxNoHit() {
        // stops before reaching the box
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(1,0,0), BOX);
        assertTrue(r.supported());
        assertFalse(r.hit(), "stops at x=-2, gap from face x=-1 is 1 > r=0.5");
    }

    @Test void hugeCoordsNoMiss() {
        var big = AABB.of(1e8-1, -1, -1, 1e8+1, 1, 1);
        var r = ccd.sweepSphereBox(new Vector3(1e8-10, 0, 0), 0.5, new Vector3(20,0,0), big);
        assertTrue(r.supported());
        assertTrue(r.hit(), "huge coordinates must be handled");
    }
}
