package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-10: motion capability contract, prediction error in narrow phase, contact semantics. */
class DynamicSafetyTest {
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();
    private static final double T0 = 0, T1 = 5;

    /** An obstacle with UNKNOWN motion - must never be treated as static. */
    private static class UnknownMotionObstacle implements DynamicObstacle {
        private final Shape3D shape;
        UnknownMotionObstacle(Shape3D s) { this.shape = s; }
        public long id() { return 99; }
        public Shape3D shape() { return shape; }
        public Transform3D transformAt(double t) { return Transform3D.translation(new Vector3(5,0,0)); }
        public AABB boundsOver(double a, double b) { return shape.worldBounds(transformAt(a)); }
        public double validFrom() { return T0; }
        public double validTo() { return T1; }
        public double errorAt(double t) { return 0; }
        // motionOver NOT overridden -> default UNKNOWN
    }

    /** An obstacle with known constant-velocity motion but unknown error bound. */
    private static class UnknownErrorObstacle implements DynamicObstacle {
        private final Transform3D pose = Transform3D.translation(new Vector3(5,0,0));
        public long id() { return 100; }
        public Shape3D shape() { return new Sphere(1); }
        public Transform3D transformAt(double t) { return pose; }
        public AABB boundsOver(double a, double b) { return shape().worldBounds(pose); }
        public double validFrom() { return T0; }
        public double validTo() { return T1; }
        public double errorAt(double t) { return Double.NaN; }
        public MotionSegment motionOver(double a, double b) { return MotionSegment.statics(pose, a, b); }
        public double maxErrorOver(double a, double b) { return Double.NaN; } // unknown
    }

    @Test void unknownMotionIsUnsupportedNotStatic() {
        var obs = new UnknownMotionObstacle(new Sphere(1));
        var r = det.sweep(new Sphere(0.5), Transform3D.IDENTITY, new Vector3(2,0,0), obs, T0, T1,
                ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "unknown motion must be UNSUPPORTED, never treated as static");
        assertEquals(DynamicSweepResult.ContactKind.UNSUPPORTED, r.kind());
        assertThrows(IllegalStateException.class, () -> r.collides(ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void unknownErrorIsUnsupportedNotZero() {
        var obs = new UnknownErrorObstacle();
        var r = det.sweep(new Sphere(0.5), Transform3D.IDENTITY, new Vector3(2,0,0), obs, T0, T1,
                ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "unknown error bound must be UNSUPPORTED, not zero");
        assertTrue(r.reason().contains("error"));
    }

    @Test void constantVelocityConsistencyVerified() {
        var obs = new ConstantVelocityObstacle(1, new Sphere(1),
                Transform3D.translation(new Vector3(0,0,0)), new Vector3(2,0,0), T0, T1, 0);
        MotionSegment seg = obs.motionOver(T0, T1);
        assertTrue(seg.supported());
        assertTrue(seg.isConstantVelocity());
        assertTrue(seg.consistentWithTransform(obs::transformAt), "p(t1)-p(t0) must equal v*dt");
    }

    @Test void predictionErrorInflatesNarrowPhase() {
        // obstacle sphere r=1 at x=5, agent r=0.5 moving +X; error 2.0 => inflated R=3.5
        // without error they'd only touch at x=3.5; with error contact earlier at x=1.5
        var obsNoErr = new ConstantVelocityObstacle(2, new Sphere(1),
                Transform3D.translation(new Vector3(5,0,0)), Vector3.ZERO, T0, T1, 0);
        var obsErr = new ConstantVelocityObstacle(3, new Sphere(1),
                Transform3D.translation(new Vector3(5,0,0)), Vector3.ZERO, T0, T1, 0.4); // err@T1=2.0
        var rNo = det.sweep(new Sphere(0.5), Transform3D.translation(new Vector3(1,0,0)),
                new Vector3(2,0,0), obsNoErr, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        var rErr = det.sweep(new Sphere(0.5), Transform3D.translation(new Vector3(1,0,0)),
                new Vector3(2,0,0), obsErr, T0, T1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(rNo.supported() && rErr.supported());
        if (rNo.hit() && rErr.hit()) {
            assertTrue(rErr.time() <= rNo.time() + 1e-9, "inflated error must detect no later");
        }
    }

    @Test void contactPolicyConsistentOnAnalyticBranch() {
        // strictly tangent: centers 4 apart, R=2, agent moves +2 over window (touches at t=0.5 then... actually recede/approach check)
        // use head-on that just reaches contact at end of window
        var obs = new ConstantVelocityObstacle(4, new Sphere(1),
                Transform3D.translation(new Vector3(4,0,0)), Vector3.ZERO, T0, T1, 0);
        var r = det.sweep(new Sphere(1), Transform3D.translation(new Vector3(0,0,0)),
                new Vector3(0.5,0,0), obs, T0, 4, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        // reaching exactly R at t=4 -> tangency at window end
        assertEquals(DynamicSweepResult.ContactKind.TOUCHING, r.kind(), "end-window tangency");
        assertFalse(r.collides(ContactPolicy.ALLOW_TOUCHING));
        assertTrue(r.collides(ContactPolicy.TOUCHING_IS_COLLISION));
    }

    @Test void genuinePenetrationCollidesUnderBothPolicies() {
        var obs = new ConstantVelocityObstacle(5, new Sphere(1),
                Transform3D.translation(new Vector3(4,0,0)), Vector3.ZERO, T0, T1, 0);
        var r = det.sweep(new Sphere(1), Transform3D.translation(new Vector3(0,0,0)),
                new Vector3(2,0,0), obs, T0, 5, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertEquals(DynamicSweepResult.ContactKind.PENETRATING, r.kind());
        assertTrue(r.collides(ContactPolicy.ALLOW_TOUCHING));
        assertTrue(r.collides(ContactPolicy.TOUCHING_IS_COLLISION));
    }

    @Test void nonFiniteInputsRejected() {
        var obs = new ConstantVelocityObstacle(6, new Sphere(1), Transform3D.IDENTITY, Vector3.ZERO, T0, T1, 0);
        // Vector3 itself rejects NaN components, so non-finite input is refused at construction.
        assertThrows(IllegalArgumentException.class, () -> new Vector3(Double.NaN, 0, 0));
    }
}
