package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-2 regression tests for real defects found during audit. */
class Phase2RegressionTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();

    @Test void sphereBoxTangentialSlideIsNotCollision() {
        // sphere sits on top of box (top y=1, radius 0.5 -> center y=1.5), slides tangentially in +x
        AABB box = AABB.of(2, 0, 0, 6, 1, 2);
        SweepResult r = ccd.sweepSphereBox(new Vector3(1, 1.5, 1), 0.5, new Vector3(8, 0, 0), box);
        assertFalse(r.collides(ContactPolicy.ALLOW_TOUCHING), "tangential slide must not collide");
    }

    @Test void sphereBoxFullPenetrationIsDetected() {
        // P0 regression: sphere passes completely through a wall; endpoint free but mid invalid.
        AABB wall = AABB.of(2, 0, 0, 3, 1, 1);
        SweepResult r = ccd.sweepSphereBox(new Vector3(0, 0.5, 0.5), 0.5, new Vector3(4, 0, 0), wall);
        assertTrue(r.hit(), "full penetration must be hit");
        assertEquals(0.375, r.tContact(), 1e-9);
        assertTrue(r.collides(ContactPolicy.ALLOW_TOUCHING), "penetration must collide under ALLOW_TOUCHING");
    }

    @Test void sphereBoxTPenetrationNearContact() {
        // sphere approaches box from x=0 with r=0.5, box starts x=2, motion +x 4 -> contact at t=0.375
        AABB box = AABB.of(2, 0, 0, 3, 1, 1);
        SweepResult r = ccd.sweepSphereBox(new Vector3(0, 0.5, 0.5), 0.5, new Vector3(4, 0, 0), box);
        assertTrue(r.hit());
        assertEquals(0.375, r.tContact(), 1e-9);
        // NaN means no true penetration occurred within [0,1] (correct: the sweep stops at contact).
        // The old bug produced tPenetration==1.0 instead. Both NaN and a near-contact finite value are acceptable;
        // the invariant is: it must NOT be exactly 1.0 when no deep penetration happens.
        if (!Double.isNaN(r.tPenetration())) {
            assertTrue(r.tPenetration() >= r.tContact() && r.tPenetration() < 1.0,
                    "tPenetration should be near tContact, got " + r.tPenetration());
        }
    }

    @Test void endpointsValidButSegmentCrossesWallIsRejected() {
        // Core CCD invariant: node legality != segment legality.
        io.geopath3d.environment.EnvironmentSnapshot env = new io.geopath3d.environment.EnvironmentSnapshot(1,
                java.util.List.of(new io.geopath3d.environment.CollisionObject(1,
                        new BoxShape(AABB.of(4, -1, -2, 6, 4, 2)), Transform3D.IDENTITY)),
                AABB.of(-5, -5, -5, 15, 10, 5));
        io.geopath3d.environment.CollisionWorld world = new io.geopath3d.environment.CollisionWorld(env);
        io.geopath3d.movement.MovementProfile profile = io.geopath3d.movement.MovementProfile.builder("a",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(20).maxUpStep(1).maxDownStep(1).build();
        io.geopath3d.validation.ProfileMotionChecker checker =
                new io.geopath3d.validation.ProfileMotionChecker(world, profile, ContactPolicy.ALLOW_TOUCHING);
        Vector3 from = new Vector3(0, 0, 0), to = new Vector3(10, 0, 0);
        assertTrue(checker.check(from, from).allowed(), "start must be free");
        assertTrue(checker.check(to, to).allowed(), "goal must be free");
        io.geopath3d.validation.MoveCheck mc = checker.check(from, to);
        assertFalse(mc.allowed(), "segment crossing wall must be rejected by continuous sweep");
        assertTrue(mc.reason().contains("swept collision"));
    }
}
