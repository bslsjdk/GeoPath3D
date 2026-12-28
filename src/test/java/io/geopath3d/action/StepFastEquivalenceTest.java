package io.geopath3d.action;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-38 step 3b: the allocation-free step path ({@code JumpDynamics.step} / {@code stepFast})
 * must be bit-identical to the frozen pre-rewrite reference {@code stepReference} on random
 * inputs: same support verdict, same position/velocity bits, same flags and adjusted deltas.
 * This is the per-tick basis for the guarantee that ActionGenerator output does not change.
 */
class StepFastEquivalenceTest {
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final double F = 64.0;

    private static EnvironmentSnapshot world(Random rnd) {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -3; x <= 3; x++) for (int z = -3; z <= 3; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 68; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        // random obstacles: boxes, a compound shape and a rotated (unsupported) box
        for (int k = 0; k < 6; k++) {
            double x = rnd.nextInt(5) - 2, z = rnd.nextInt(5) - 2;
            double h = 0.3 + rnd.nextDouble() * 1.2;
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 64, z, x + 0.5, 64 + h, z + 0.5)), Transform3D.IDENTITY));
        }
        objs.add(new CollisionObject(id++, new io.geopath3d.geometry.CompoundShape(List.of(
                new BoxShape(AABB.of(0, 0, 0, 0.5, 0.5, 0.5)),
                new BoxShape(AABB.of(0.5, 0, 0, 1.0, 0.5, 0.5)))),
                Transform3D.translation(new Vector3(-1.0, 64, 1.0))));
        if (rnd.nextBoolean()) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(1.5, 64, 1.5, 2.0, 65.0, 2.0)),
                    Transform3D.translation(new Vector3(1.5, 64, 1.5))));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-4, 62, -4, 5, 70, 5), new SurfacePropertyMap(surf));
    }

    private static String bits(double v) { return Long.toHexString(Double.doubleToLongBits(v)); }

    @Test
    void randomStepsAreBitIdenticalToReference() {
        Random rnd = new Random(20261227L);
        Shape3D body = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        int okCount = 0, unsupportedCount = 0, compared = 0;
        for (int iter = 0; iter < 6; iter++) {
            EnvironmentSnapshot snap = world(rnd);
            CollisionWorld cw = new CollisionWorld(snap);
            EnvironmentMotionQuery env = new SnapshotMotionQuery(snap);
            for (int i = 0; i < 400; i++) {
                double px = -2.0 + rnd.nextDouble() * 4.0;
                double py = F + (rnd.nextInt(4) == 0 ? rnd.nextDouble() * 1.2 : 0.0);
                double pz = -2.0 + rnd.nextDouble() * 4.0;
                double vx = (rnd.nextDouble() - 0.5) * 0.6;
                double vy = (rnd.nextDouble() - 0.5) * 0.8;
                double vz = (rnd.nextDouble() - 0.5) * 0.6;
                boolean onGround = rnd.nextBoolean();
                float yaw = (float) (rnd.nextDouble() * 360.0 - 180.0);
                boolean sprinting = rnd.nextInt(4) == 0;
                boolean sneaking = rnd.nextInt(4) == 0;
                double forward = rnd.nextInt(3) - 1;
                double sideways = rnd.nextInt(3) - 1;
                boolean jumping = rnd.nextInt(3) == 0;
                JumpDynamics.State state = new JumpDynamics.State(new Vector3(px, py, pz),
                        new Vector3(vx, vy, vz), onGround, yaw, sprinting, sneaking);
                JumpDynamics.TickInput input = new JumpDynamics.TickInput(forward, sideways, jumping);

                JumpDynamics.StepResult ref = JumpDynamics.stepReference(P, cw, body, state, input, 80, env);
                JumpDynamics.StepResult got = JumpDynamics.step(P, cw, body, state, input, 80, env, new ArrayList<>());
                assertEquals(ref.ok(), got.ok(), "support verdict i=" + i);
                if (!ref.ok()) {
                    assertEquals(ref.reason(), got.reason(), "unsupported reason i=" + i);
                    unsupportedCount++;
                } else {
                    okCount++;
                    assertEquals(bits(ref.state().position().x()), bits(got.state().position().x()), "px i=" + i);
                    assertEquals(bits(ref.state().position().y()), bits(got.state().position().y()), "py i=" + i);
                    assertEquals(bits(ref.state().position().z()), bits(got.state().position().z()), "pz i=" + i);
                    assertEquals(bits(ref.state().velocity().x()), bits(got.state().velocity().x()), "vx i=" + i);
                    assertEquals(bits(ref.state().velocity().y()), bits(got.state().velocity().y()), "vy i=" + i);
                    assertEquals(bits(ref.state().velocity().z()), bits(got.state().velocity().z()), "vz i=" + i);
                    assertEquals(ref.state().onGround(), got.state().onGround(), "onGround i=" + i);
                    assertEquals(bits(ref.requestedDelta().x()), bits(got.requestedDelta().x()), "rvx i=" + i);
                    assertEquals(bits(ref.requestedDelta().y()), bits(got.requestedDelta().y()), "rvy i=" + i);
                    assertEquals(bits(ref.requestedDelta().z()), bits(got.requestedDelta().z()), "rvz i=" + i);
                    assertEquals(bits(ref.adjustedDelta().x()), bits(got.adjustedDelta().x()), "ax i=" + i);
                    assertEquals(bits(ref.adjustedDelta().y()), bits(got.adjustedDelta().y()), "ay i=" + i);
                    assertEquals(bits(ref.adjustedDelta().z()), bits(got.adjustedDelta().z()), "az i=" + i);
                    assertEquals(ref.hitX(), got.hitX(), "hitX i=" + i);
                    assertEquals(ref.hitZ(), got.hitZ(), "hitZ i=" + i);
                    assertEquals(ref.groundCollision(), got.groundCollision(), "groundCollision i=" + i);
                    assertEquals(ref.steppedUp(), got.steppedUp(), "steppedUp i=" + i);
                    assertEquals(ref.state().yawDegrees(), got.state().yawDegrees());
                    assertEquals(ref.state().sprinting(), got.state().sprinting());
                }
                compared++;
            }
        }
        assertEquals(2400, compared);
        assertTrue(okCount > 100, "expected many supported steps, got " + okCount);
        assertTrue(unsupportedCount >= 0);
    }

    @Test
    void constantEnvironmentAndMissingEnvironmentMatchReference() {
        EnvironmentSnapshot snap = world(new Random(7L));
        CollisionWorld cw = new CollisionWorld(snap);
        Shape3D body = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        JumpDynamics.State state = new JumpDynamics.State(new Vector3(0.5, F, 0.5), new Vector3(0.1, -0.08, 0.0),
                true, 0f, false);
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1, 0, false);
        EnvironmentMotionQuery constant = EnvironmentMotionQuery.constant(P);
        JumpDynamics.StepResult r1 = JumpDynamics.stepReference(P, cw, body, state, in, 80, constant);
        JumpDynamics.StepResult r2 = JumpDynamics.step(P, cw, body, state, in, 80, constant, new ArrayList<>());
        assertEquals(r1.ok(), r2.ok());
        if (r1.ok()) {
            assertEquals(bits(r1.state().position().x()), bits(r2.state().position().x()));
            assertEquals(bits(r1.state().velocity().z()), bits(r2.state().velocity().z()));
        }
        JumpDynamics.StepResult missingRef = JumpDynamics.stepReference(P, cw, body, state, in, 80, null);
        JumpDynamics.StepResult missingGot = JumpDynamics.step(P, cw, body, state, in, 80, null, new ArrayList<>());
        assertFalse(missingRef.ok());
        assertFalse(missingGot.ok());
        assertEquals(missingRef.reason(), missingGot.reason());
    }
}
