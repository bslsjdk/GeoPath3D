package io.geopath3d.view;

import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class ViewTest {
    private static final NumericTolerance T = NumericTolerance.DEFAULT;

    @Test void viewDirectionConventions() {
        ViewDirection d0 = ViewDirection.of(0, 0);
        assertTrue(d0.forward().approxEquals(new Vector3(0, 0, 1), T));
        assertTrue(d0.right().approxEquals(new Vector3(-1, 0, 0), T)); // facing +Z(south), right is -X(west)
        assertTrue(d0.up().approxEquals(new Vector3(0, 1, 0), T));
        ViewDirection east = ViewDirection.of(Math.PI / 2, 0);
        assertTrue(east.forward().approxEquals(new Vector3(-1, 0, 0), T));
        ViewDirection down = ViewDirection.of(0, Math.PI / 2);
        assertTrue(down.forward().approxEquals(new Vector3(0, -1, 0), T));
        // near-vertical: right must not be NaN/degenerate
        ViewDirection nearUp = ViewDirection.of(0.3, -Math.PI / 2 + 1e-8);
        assertTrue(Double.isFinite(nearUp.right().length()));
        assertTrue(nearUp.right().length() > 0.9);
        assertEquals(-Math.PI, ViewDirection.of(Math.PI, 0).yaw(), 1e-12);
    }

    @Test void yawNormalizationAndDelta() {
        ViewDirection a = ViewDirection.of(Math.PI - 0.1, 0);
        ViewDirection b = ViewDirection.of(-Math.PI + 0.1, 0);
        double[] d = a.deltaTo(b);
        assertEquals(0.2, d[0], 1e-9);
        ViewDirection mid = a.interpolate(b, 0.5);
        assertTrue(Math.abs(mid.yaw()) < 1e-9 || Math.abs(Math.abs(mid.yaw()) - Math.PI) < 1e-9);
    }

    @Test void frustumPointAndVolumeTests() {
        CameraPose cam = CameraPose.of(Vector3.ZERO, 0, 0);
        FieldOfView fov = FieldOfView.fromVertical(Math.PI / 3, 16.0 / 9.0, 100);
        ViewFrustum fr = ViewFrustum.from(cam, fov);
        assertTrue(fr.contains(new Vector3(0, 0, 10)));
        assertFalse(fr.contains(new Vector3(0, 0, -10)));
        assertFalse(fr.contains(new Vector3(0, 0, 200)));
        assertTrue(fr.intersects(new Sphere(1), Transform3D.translation(new Vector3(0, 0, 10))));
        assertFalse(fr.intersects(new Sphere(1), Transform3D.translation(new Vector3(0, 0, -10))));
        assertTrue(fr.intersects(AABB.of(-1, -1, 8, 1, 1, 12)));
        assertFalse(fr.intersects(AABB.of(-1, -1, -12, 1, 1, -8)));
        OBB behind = new OBB(new Vector3(0, 0, -10), new Vector3(1, 1, 1), Quaternion.IDENTITY);
        assertFalse(fr.intersects(behind));
    }

    @Test void lineOfSightOcclusion() {
        AABB world = AABB.of(-50, -50, -50, 50, 50, 50);
        EnvironmentSnapshot env = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(1, new BoxShape(AABB.of(-1, -1, 4, 1, 1, 5)), Transform3D.IDENTITY)), world);
        CollisionWorld cw = new CollisionWorld(env);
        LineOfSight los = new LineOfSight(cw, 0.05);
        assertTrue(los.visible(new Vector3(0, 0, 0), new Vector3(0, 0, 2)));
        assertFalse(los.visible(new Vector3(0, 0, 0), new Vector3(0, 0, 10)));
        // frustum + LOS combined: target off-axis is culled
        CameraPose cam = CameraPose.of(Vector3.ZERO, 0, 0);
        assertFalse(los.visible(cam, FieldOfView.fromVertical(Math.PI / 3, 1, 100), new Vector3(50, 0, 10)));
    }

    @Test void viewPlannerTrajectoryAndCost() {
        List<Vector3> wp = List.of(new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(2, 0, 1), new Vector3(2, 0, 2));
        ViewPlanner vp = new ViewPlanner(Math.PI / 8);
        List<CameraPose> travel = vp.faceTravelDirection(wp, new Vector3(0, 1.6, 0));
        assertEquals(4, travel.size());
        assertEquals(new Vector3(0, 1.6, 0), travel.get(0).position());
        assertTrue(vp.angularCost(travel) > 0);
        List<CameraPose> track = vp.trackTarget(wp, new Vector3(0, 1.6, 0), new Vector3(10, 0, 10));
        assertEquals(4, track.size());
        List<CameraPose> blend = vp.blended(wp, new Vector3(0, 1.6, 0), new Vector3(10, 0, 10), 0.5);
        assertEquals(4, blend.size());
        // rotation rate honored
        double[] d = travel.get(1).direction().deltaTo(travel.get(2).direction());
        assertTrue(Math.abs(d[0]) <= Math.PI / 8 + 1e-9);
    }
}
