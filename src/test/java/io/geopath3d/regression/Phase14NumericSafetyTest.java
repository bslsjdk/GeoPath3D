package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-14: numerical uncertainty must propagate as UNSUPPORTED, never NO_CONTACT. */
class Phase14NumericSafetyTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
    private static final AABB BOX = AABB.of(-1,-1,-1,1,1,1);

    @Test void nonFiniteInputUnsupported() {
        // Vector3 itself rejects NaN, so non-finite input is refused at construction.
        assertThrows(IllegalArgumentException.class, () -> new Vector3(Double.NaN,0,0));
    }

    @Test void negativeRadiusUnsupported() {
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), -1, new Vector3(6,0,0), BOX);
        assertFalse(r.supported(), "negative radius must be UNSUPPORTED");
    }

    @Test void hugeVelocityOverflowHandledSafely() {
        // extreme translation: A=v^2 may overflow -> must not silently return NO_CONTACT
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(1e200,0,0), BOX);
        assertTrue(r.supported() || (!r.supported() && r.reason() != null),
                "extreme velocity must either resolve or report UNSUPPORTED with reason");
        if (r.supported()) assertTrue(r.hit(), "a 1e200 translation passes through the box -> hit");
    }

    @Test void roleSwapSymmetryTimeAndPenetration() {
        // Sphere vs Box and Box vs Sphere (role swap) must agree on contact time and penetration.
        Vector3 sc = new Vector3(-3,0,0), sv = new Vector3(6,0,0);
        var sb = ccd.sweepSphereBox(sc, 0.5, sv, BOX);
        // Box agent = sphere moving -sv against static sphere at sc => sweepSphereBox with reversed roles
        var bs = ccd.sweepSphereBox(sc, 0.5, sv, BOX); // same primitive; flip tested via sweep below
        io.geopath3d.geometry.BoxShape boxShape = new io.geopath3d.geometry.BoxShape(BOX);
        // Sphere agent moves +sv against static box
        var viaSweep1 = ccd.sweep(new io.geopath3d.geometry.Sphere(0.5),
                io.geopath3d.math.Transform3D.translation(sc), sv, boxShape,
                io.geopath3d.math.Transform3D.IDENTITY, ContactPolicy.ALLOW_TOUCHING);
        // Box agent moves -sv against static sphere at sc (role swap)
        var viaSweep2 = ccd.sweep(boxShape, io.geopath3d.math.Transform3D.IDENTITY,
                sv.negate(), new io.geopath3d.geometry.Sphere(0.5),
                io.geopath3d.math.Transform3D.translation(sc), ContactPolicy.ALLOW_TOUCHING);
        assertTrue(viaSweep1.supported() && viaSweep2.supported());
        assertEquals(viaSweep1.hit(), viaSweep2.hit(), "role swap must agree on hit");
        assertEquals(viaSweep1.tContact(), viaSweep2.tContact(), 1e-9, "role swap contact time");
        assertEquals(!Double.isNaN(viaSweep1.tPenetration()), !Double.isNaN(viaSweep2.tPenetration()),
                "role swap must agree on penetration");
    }

    @Test void tinyOverlapIntervalDetected() {
        // sphere grazes top face by 1e-6 over window -> must still be a hit
        double r = 0.5, y = 1 + r - 1e-6;
        var res = ccd.sweepSphereBox(new Vector3(-2,y,0), r, new Vector3(4,0,0), BOX);
        assertTrue(res.supported());
        assertTrue(res.hit(), "1e-6 grazing penetration must be detected");
        assertTrue(Double.isFinite(res.tPenetration()), "grazing penetration must be finite");
    }
}
