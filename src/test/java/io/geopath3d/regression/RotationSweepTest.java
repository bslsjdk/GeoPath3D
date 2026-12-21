package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-4: unsupported rotated sweeps must be explicitly rejected, not silently passed. */
class RotationSweepTest {
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();

    @Test void rotatedBoxSweepIsExplicitlyUnsupported() {
        BoxShape mover = new BoxShape(AABB.of(-0.5, 0, -0.5, 0.5, 2, 0.5));
        BoxShape obs = new BoxShape(AABB.of(5, 0, 0, 6, 3, 2));
        Quaternion r90 = Quaternion.fromAxisAngle(Vector3.UNIT_Y, Math.PI / 2);
        Transform3D start = Transform3D.of(r90, Vector3.ZERO);
        SweepResult r = ccd.sweep(mover, start, new Vector3(10, 0, 0), obs, Transform3D.IDENTITY,
                ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "rotated BoxShape sweep must be explicitly unsupported");
        assertNotNull(r.reason());
        assertTrue(r.reason().contains("rotated sweep not supported"));
        assertThrows(IllegalStateException.class, () -> r.collides(ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void rotatedObbSweepIsAlsoRejected() {
        // Phase-5: rotating OBB was proven to return "safe" on penetrating cases because
        // sweepObbObb keeps the start orientation axes (no slerp). Must be rejected too.
        OBB a = new OBB(Vector3.ZERO, new Vector3(0.5, 0.5, 0.5), Quaternion.IDENTITY);
        OBB b = new OBB(new Vector3(4, 0, 0), new Vector3(0.5, 0.5, 0.5), Quaternion.IDENTITY);
        Quaternion q45 = Quaternion.fromAxisAngle(Vector3.UNIT_Y, Math.PI / 4);
        SweepResult r = ccd.sweep(a, Transform3D.rotation(q45), new Vector3(10, 0, 0), b, Transform3D.IDENTITY,
                ContactPolicy.ALLOW_TOUCHING);
        assertFalse(r.supported(), "rotating OBB must be explicitly unsupported (no true rotating sweep)");
        assertNotNull(r.reason());
    }

    @Test void translationOnlySweepUnchanged() {
        BoxShape mover = new BoxShape(AABB.of(-0.5, 0, -0.5, 0.5, 2, 0.5));
        BoxShape obs = new BoxShape(AABB.of(5, 0, 0, 6, 3, 2));
        SweepResult r = ccd.sweep(mover, Transform3D.translation(Vector3.ZERO), new Vector3(10, 0, 0),
                obs, Transform3D.IDENTITY, ContactPolicy.ALLOW_TOUCHING);
        assertTrue(r.supported());
        assertTrue(r.hit());
    }
}
