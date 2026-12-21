package io.geopath3d.collision;

import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class CollisionTest {
    private static final NumericTolerance T = NumericTolerance.DEFAULT;
    private final CollisionDetector d = new CollisionDetector(T);
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector(T);
    private final Transform3D I = Transform3D.IDENTITY;

    private static BoxShape box(double x0, double y0, double z0, double x1, double y1, double z1) {
        return new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1));
    }

    @Test void aabbOps() {
        AABB a = AABB.of(0, 0, 0, 1, 1, 1), b = AABB.of(0.5, 0.5, 0.5, 2, 2, 2);
        assertTrue(a.intersects(b));
        assertEquals(AABB.of(0.5, 0.5, 0.5, 1, 1, 1), a.intersect(b));
        assertEquals(AABB.of(0, 0, 0, 2, 2, 2), a.union(b));
        assertEquals(1.0, a.volume(), 0.0);
        assertEquals(6.0, a.surfaceArea(), 0.0);
        assertEquals(0.5, a.distanceTo(AABB.of(1.5, 0, 0, 2, 1, 1)), 1e-12);
        assertEquals(0.0, a.distanceTo(b), 0.0);
        assertTrue(a.contains(new Vector3(0.5, 0.5, 0.5)));
        assertFalse(a.contains(new Vector3(1.1, 0.5, 0.5)));
        assertEquals(new Vector3(0.5, 0.5, 0.5), a.closestPoint(new Vector3(0.5, 0.5, 0.5)));
        assertEquals(-0.5, a.signedDistance(new Vector3(0.5, 0.5, 0.5)), 1e-12);
        assertEquals(0.5, a.signedDistance(new Vector3(-0.5, 0.5, 0.5)), 1e-12);
        assertEquals(0.0, a.signedDistance(new Vector3(0.0, 0.5, 0.5)), 1e-12);
        assertThrows(IllegalArgumentException.class, () -> AABB.of(2, 0, 0, 1, 1, 1));
        assertThrows(IllegalArgumentException.class, () -> AABB.of(Double.NaN, 0, 0, 1, 1, 1));
        AABB zero = AABB.of(3, 3, 3, 3, 3, 3);
        assertTrue(zero.contains(new Vector3(3, 3, 3)));
        assertEquals(0.0, zero.volume(), 0.0);
        assertEquals(0.5, AABB.of(0, 0, 0, 1, 1, 1).segmentIntersection(new Vector3(-1, 0.5, 0.5), new Vector3(1, 0.5, 0.5)), 1e-12);
        assertNull(AABB.of(0, 0, 0, 1, 1, 1).segmentIntersection(new Vector3(-1, 2, 0.5), new Vector3(0, 2, 0.5)));
        // negative coordinates
        AABB neg = AABB.of(-3.5, -2.5, -1.5, -0.5, -0.5, 0.5);
        assertTrue(neg.contains(new Vector3(-1.0, -1.0, 0.0)));
        assertEquals(3.0 * 2.0 * 2.0, neg.volume(), 1e-12);
    }

    @Test void boxBoxStates() {
        CollisionResult sep = d.boxBox(AABB.of(0, 0, 0, 1, 1, 1), AABB.of(3, 0, 0, 4, 1, 1));
        assertEquals(CollisionState.SEPARATED, sep.state());
        assertEquals(2.0, sep.signedDistance().getAsDouble(), 1e-12);
        assertEquals(CollisionState.TOUCHING, d.boxBox(AABB.of(0, 0, 0, 1, 1, 1), AABB.of(1, 0, 0, 2, 1, 1)).state());
        CollisionResult pen = d.boxBox(AABB.of(0, 0, 0, 1, 1, 1), AABB.of(0.75, 0, 0, 2, 1, 1));
        assertEquals(CollisionState.PENETRATING, pen.state());
        assertEquals(0.25, pen.penetrationDepth(), 1e-12);
        assertFalse(pen.isColliding(ContactPolicy.ALLOW_TOUCHING) == false);
        CollisionResult touch = d.boxBox(AABB.of(0, 0, 0, 1, 1, 1), AABB.of(1, 0, 0, 2, 1, 1));
        assertFalse(touch.isColliding(ContactPolicy.ALLOW_TOUCHING));
        assertTrue(touch.isColliding(ContactPolicy.TOUCHING_IS_COLLISION));
        // diagonal separation distance
        CollisionResult diag = d.boxBox(AABB.of(0, 0, 0, 1, 1, 1), AABB.of(4, 5, 1, 5, 6, 2));
        assertEquals(5.0, diag.signedDistance().getAsDouble(), 1e-12);
    }

    @Test void spherePairs() {
        CollisionResult r = d.sphereSphere(new Vector3(0, 0, 0), 1, new Vector3(3, 0, 0), 1);
        assertEquals(CollisionState.SEPARATED, r.state());
        assertEquals(1.0, r.signedDistance().getAsDouble(), 1e-12);
        assertEquals(CollisionState.TOUCHING, d.sphereSphere(new Vector3(0, 0, 0), 1, new Vector3(2, 0, 0), 1).state());
        assertEquals(CollisionState.PENETRATING, d.sphereSphere(new Vector3(0, 0, 0), 1, new Vector3(1.5, 0, 0), 1).state());
        CollisionResult sb = d.sphereBox(new Vector3(-0.5, 0.5, 0.5), 0.5, AABB.of(0, 0, 0, 1, 1, 1));
        assertEquals(CollisionState.TOUCHING, sb.state());
        assertEquals(0.0, sb.signedDistance().getAsDouble(), 1e-12);
        CollisionResult inside = d.sphereBox(new Vector3(0.5, 0.5, 0.5), 0.1, AABB.of(0, 0, 0, 1, 1, 1));
        assertEquals(CollisionState.PENETRATING, inside.state());
        assertEquals(0.6, inside.penetrationDepth(), 1e-12);
        CollisionResult far = d.sphereBox(new Vector3(5, 5, 5), 1, AABB.of(0, 0, 0, 1, 1, 1));
        assertEquals(CollisionState.SEPARATED, far.state());
        assertEquals(Math.sqrt(48) - 1, far.signedDistance().getAsDouble(), 1e-12);
    }

    @Test void obbPairs() {
        OBB a = new OBB(new Vector3(0, 0, 0), new Vector3(1, 1, 1), Quaternion.IDENTITY);
        OBB b = new OBB(new Vector3(1.5, 0, 0), new Vector3(1, 1, 1), Quaternion.IDENTITY);
        assertEquals(CollisionState.PENETRATING, d.obbObb(a, b).state());
        OBB far = new OBB(new Vector3(3, 0, 0), new Vector3(1, 1, 1), Quaternion.IDENTITY);
        assertEquals(CollisionState.SEPARATED, d.obbObb(a, far).state());
        // rotated 45 degrees around Y: corners reach sqrt(2) ~ 1.414 along x, so centers 2.7 apart overlap
        Quaternion q45 = Quaternion.fromAxisAngle(Vector3.UNIT_Y, Math.PI / 4);
        OBB rot = new OBB(new Vector3(2.4, 0, 0), new Vector3(1, 1, 1), q45);
        assertEquals(CollisionState.PENETRATING, d.obbObb(a, rot).state());
        OBB rotFar = new OBB(new Vector3(2.7, 0, 0), new Vector3(1, 1, 1), q45);
        assertEquals(CollisionState.SEPARATED, d.obbObb(a, rotFar).state());
        // rotation via transform
        OBB local = new OBB(Vector3.ZERO, new Vector3(1, 1, 1), Quaternion.IDENTITY);
        OBB world = CollisionDetector.worldObb(local, Transform3D.of(q45, new Vector3(5, 0, 0)));
        assertTrue(world.center().approxEquals(new Vector3(5, 0, 0), T));
        assertTrue(world.contains(new Vector3(5 + 1.3, 0, 0)));
        assertFalse(world.contains(new Vector3(5 + 1.5, 0, 0)));
    }

    @Test void compoundAndUnsupported() {
        CompoundShape stairs = CompoundShape.ofAabbs(List.of(AABB.of(0, 0, 0, 1, 0.5, 1), AABB.of(0, 0.5, 0, 0.5, 1, 1)));
        BoxShape agent = box(-0.25, 0, -0.25, 0.25, 0.5, 0.25);
        assertTrue(d.test(agent, Transform3D.translation(0.7, 0.5, 0.5), stairs, I, ContactPolicy.ALLOW_TOUCHING).isColliding(ContactPolicy.ALLOW_TOUCHING));
        assertFalse(d.test(agent, Transform3D.translation(0.75, 1.0, 0.5), stairs, I, ContactPolicy.ALLOW_TOUCHING).isColliding(ContactPolicy.ALLOW_TOUCHING));
        assertThrows(IllegalArgumentException.class, () -> new CompoundShape(List.of()));
        CollisionResult unsupported = d.test(new io.geopath3d.geometry.Capsule(Vector3.ZERO, new Vector3(0, 1, 0), 0.2), I, agent, I, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(unsupported.supported());
        assertTrue(unsupported.signedDistance().isEmpty());
        assertThrows(IllegalStateException.class, () -> unsupported.isColliding(ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void sweepAabbFastAndSlow() {
        AABB wall = AABB.of(5, 0, 0, 6, 10, 10);
        AABB mover = AABB.of(-0.5, 1, 1, 0.5, 2, 2);
        // slow: 6 units -> contact at t=4.5/6
        SweepResult slow = ccd.sweepAabb(mover, new Vector3(6, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(slow.hit());
        assertEquals(4.5 / 6.0, slow.tContact(), 1e-12);
        assertEquals(-1.0, slow.normal().x(), 1e-12);
        // fast: 100 units -> still caught, t=4.5/100
        SweepResult fast = ccd.sweepAabb(mover, new Vector3(100, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(fast.hit());
        assertEquals(4.5 / 100.0, fast.tContact(), 1e-12);
        assertTrue(fast.collides(ContactPolicy.ALLOW_TOUCHING));
        // short: 4 units -> stops just before wall, no hit
        assertFalse(ccd.sweepAabb(mover, new Vector3(4, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING).hit());
        // exact grazing touch at end
        SweepResult graze = ccd.sweepAabb(mover, new Vector3(4.5, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(graze.hit());
        assertFalse(graze.collides(ContactPolicy.ALLOW_TOUCHING));
        assertTrue(graze.collides(ContactPolicy.TOUCHING_IS_COLLISION));
        // zero displacement, separated
        assertFalse(ccd.sweepAabb(mover, Vector3.ZERO, wall, ContactPolicy.ALLOW_TOUCHING).hit());
        // starting overlapped
        SweepResult init = ccd.sweepAabb(AABB.of(5.5, 1, 1, 6.5, 2, 2), new Vector3(1, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(init.initialOverlap());
        // corner pass: diagonal through corner gap
        AABB corner = AABB.of(1, 1, 1, 2, 2, 2);
        SweepResult throughCorner = ccd.sweepAabb(AABB.of(0, 0, 0, 0.5, 0.5, 0.5), new Vector3(3, 3, 3), corner, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(throughCorner.hit());
        // diagonal that passes clear of corner
        SweepResult clear = ccd.sweepAabb(AABB.of(0, 0, 0, 0.5, 0.5, 0.5), new Vector3(3, 0, 3), corner, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(clear.hit());
        // zero-size query box vs wall
        SweepResult zero = ccd.sweepAabb(AABB.of(0, 1.5, 1.5, 0, 1.5, 1.5), new Vector3(10, 0, 0), wall, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(zero.hit());
        assertEquals(0.5, zero.tContact(), 1e-12);
    }

    @Test void sweepOtherShapes() {
        // sphere/sphere
        SweepResult ss = ccd.sweepSphereSphere(new Vector3(0, 0, 0), 1, new Vector3(10, 0, 0), new Vector3(5, 0, 0), 1, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(ss.hit());
        assertEquals(0.3, ss.tContact(), 1e-12);
        // sphere/box analytic: sphere radius 0.5 at (0,0.5,0.5), box [2,3]x[0,1]x[0,1], move +x 5
        SweepResult sb = ccd.sweepSphereBox(new Vector3(0, 0.5, 0.5), 0.5, new Vector3(5, 0, 0), AABB.of(2, 0, 0, 3, 1, 1));
        assertTrue(sb.hit());
        assertEquals(1.5 / 5.0, sb.tContact(), 1e-9);
        // sphere/box miss when passing above
        assertFalse(ccd.sweepSphereBox(new Vector3(0, 5, 0.5), 0.5, new Vector3(5, 0, 0), AABB.of(2, 0, 0, 3, 1, 1)).hit());
        // OBB sweep
        OBB oa = new OBB(new Vector3(0, 0, 0), new Vector3(0.5, 0.5, 0.5), Quaternion.IDENTITY);
        OBB ob = new OBB(new Vector3(4, 0, 0), new Vector3(0.5, 0.5, 0.5), Quaternion.IDENTITY);
        SweepResult os = ccd.sweepObbObb(oa, new Vector3(10, 0, 0), ob);
        assertTrue(os.hit());
        assertEquals(0.3, os.tContact(), 1e-9);
        // unsupported: capsule
        SweepResult un = ccd.sweep(new Capsule(Vector3.ZERO, new Vector3(0, 1, 0), 0.2), I, new Vector3(1, 0, 0),
                box(5, 0, 0, 6, 1, 1), I, ContactPolicy.ALLOW_TOUCHING);
        assertFalse(un.supported());
        // compound obstacle: two boxes, earlier hit wins
        CompoundShape comp = CompoundShape.ofAabbs(List.of(AABB.of(8, 0, 0, 9, 2, 2), AABB.of(4, 0, 0, 5, 2, 2)));
        SweepResult cs = ccd.sweep(box(0, 0, 0, 1, 1, 1), I, new Vector3(20, 0, 0), comp, I, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(cs.hit());
        assertEquals(3.0 / 20.0, cs.tContact(), 1e-12);
    }
}
