package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-15: ContactPolicy full boundary matrix + call-chain safety checks. */
class Phase15PolicyAndChainTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();
    private static final AABB BOX = AABB.of(-1,-1,-1,1,1,1);

    private static boolean collides(SweepResult r, ContactPolicy p) {
        return r.supported() && r.collides(p);
    }

    @Test void initialTangencyMatrix() {
        // initial tangency at left face, radius 0.5, centre (-1.5,0,0)
        // approach
        var appr = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(1,0,0), BOX);
        assertTrue(collides(appr, ContactPolicy.ALLOW_TOUCHING), "approach collides under ALLOW_TOUCHING");
        assertTrue(collides(appr, ContactPolicy.TOUCHING_IS_COLLISION));
        // recede
        var rec = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(-1,0,0), BOX);
        assertFalse(collides(rec, ContactPolicy.ALLOW_TOUCHING));
        assertFalse(collides(rec, ContactPolicy.TOUCHING_IS_COLLISION));
        // tangential slide
        var tan = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(0,1,0), BOX);
        assertFalse(collides(tan, ContactPolicy.ALLOW_TOUCHING), "pure tangency not collision under ALLOW_TOUCHING");
        assertTrue(collides(tan, ContactPolicy.TOUCHING_IS_COLLISION), "pure tangency is collision under STRICT");
    }

    @Test void midPathTangencyMatrix() {
        // sphere passes tangent to the top face mid-window (y=1.5, r=0.5)
        var r = ccd.sweepSphereBox(new Vector3(-3,1.5,0), 0.5, new Vector3(6,0,0), BOX);
        assertTrue(r.supported() && r.hit());
        assertTrue(Double.isNaN(r.tPenetration()), "mid-path tangency must have NaN penetration");
        assertFalse(collides(r, ContactPolicy.ALLOW_TOUCHING));
        assertTrue(collides(r, ContactPolicy.TOUCHING_IS_COLLISION));
    }

    @Test void endpointTangencyMatrix() {
        // sphere reaches exact tangent at t=1 (x=-1.5 at end)
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(1.5,0,0), BOX);
        assertTrue(r.supported() && r.hit());
        assertEquals(1.0, r.tContact(), 1e-9);
        assertTrue(Double.isNaN(r.tPenetration()), "endpoint tangency is contact only");
        assertFalse(collides(r, ContactPolicy.ALLOW_TOUCHING));
        assertTrue(collides(r, ContactPolicy.TOUCHING_IS_COLLISION));
    }

    @Test void realPenetrationMatrix() {
        var r = ccd.sweepSphereBox(new Vector3(-3,0,0), 0.5, new Vector3(6,0,0), BOX);
        assertTrue(r.supported() && r.hit());
        assertTrue(Double.isFinite(r.tPenetration()));
        assertTrue(collides(r, ContactPolicy.ALLOW_TOUCHING));
        assertTrue(collides(r, ContactPolicy.TOUCHING_IS_COLLISION));
    }

    @Test void initialPenetrationDistinctFromContact() {
        // centre inside box -> initialOverlap, not plain touching
        var r = ccd.sweepSphereBox(new Vector3(0,0,0), 0.5, new Vector3(1,0,0), BOX);
        assertTrue(r.supported());
        assertTrue(r.initialOverlap(), "initial penetration must set initialOverlap");
        assertTrue(collides(r, ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void unsupportedNeverBecomesNoHit() {
        // dynamic: unknown motion model -> UNSUPPORTED, not NO_CONTACT
        DynamicObstacle unknown = new DynamicObstacle() {
            public long id() { return 1; }
            public Shape3D shape() { return new Sphere(0.5); }
            public Transform3D transformAt(double t) { return Transform3D.IDENTITY; }
            public AABB boundsOver(double a, double b) { return new AABB(Vector3.ZERO, Vector3.ZERO); }
            public double validFrom() { return 0; }
            public double validTo() { return 10; }
            public double errorAt(double t) { return 0; }
        };
        DynamicCollisionDetector dyn = new DynamicCollisionDetector();
        var r = dyn.sweep(new Sphere(0.5), Transform3D.translation(new Vector3(-3,0,0)),
                new Vector3(6,0,0), unknown, 0, 1, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "unknown motion must be UNSUPPORTED");
        assertTrue(r.reason() != null && !r.reason().isEmpty());
    }

    @Test void nanPenetrationNotTreatedAsRealPenetration() {
        // pure tangency: NaN penetration must not be interpreted as real penetration
        var r = ccd.sweepSphereBox(new Vector3(-1.5,0,0), 0.5, new Vector3(0,1,0), BOX);
        assertTrue(Double.isNaN(r.tPenetration()));
        assertFalse(r.collides(ContactPolicy.ALLOW_TOUCHING));
        // finite tPenetration=0 (initial overlap) vs NaN (tangency) are distinct
        var ov = ccd.sweepSphereBox(new Vector3(0,0,0), 0.5, new Vector3(1,0,0), BOX);
        assertTrue(Double.isFinite(ov.tPenetration()));
    }
}
