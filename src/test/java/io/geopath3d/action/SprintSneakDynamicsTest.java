package io.geopath3d.action;

import io.geopath3d.api.MovementMode;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-40: SPRINT / SNEAK engine support: ground speed factors, sneak edge protection,
 * mode-aware action generation and verification, crouched (1.5) profile height.
 */
class SprintSneakDynamicsTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot flat() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -3; x <= 3; x++) for (int z = -3; z <= 3; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 69; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-4, 62, -4, 5, 70, 5), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot platformEdge() {
        // single floor block [0,1]x[63,64]x[0,1]: walking +X off it falls, sneaking must stop
        List<CollisionObject> objs = List.of(
                new CollisionObject(1, new BoxShape(AABB.of(0, 63, 0, 1, 64, 1)), Transform3D.IDENTITY));
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        surf.put(SurfacePropertyMap.pack(0, 63, 0), SurfaceProperties.defaultSurface());
        for (int y = 64; y <= 69; y++) surf.put(SurfacePropertyMap.pack(0, y, 0), SurfaceProperties.defaultSurface());
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 62, -2, 3, 70, 3), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot lowTunnel() {
        // flat floor + ceiling at y=65.5: standing (1.8) overlaps, crouching (1.5) fits
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -3; x <= 3; x++) for (int z = -3; z <= 3; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 69; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(-3, 65.5, -3, 4, 66, 4)), Transform3D.IDENTITY));
        return new EnvironmentSnapshot(1, objs, AABB.of(-4, 62, -4, 5, 70, 5), new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap, MovementMode mode) {
        PlayerState ps = PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
        return MinecraftPlayerProfiles.fromStateForMode(ps, P, new SnapshotMotionQuery(snap), true, mode);
    }

    private static String bits(double v) { return Long.toHexString(Double.doubleToLongBits(v)); }

    @Test
    void sprintAndSneakGroundSpeedFactorsApplyInStep() {
        CollisionWorld cw = new CollisionWorld(flat());
        BoxShape body = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        Vector3 rest = JumpDynamics.restVelocity(P);
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1.0, 0.0, false);
        JumpDynamics.State walk = new JumpDynamics.State(new Vector3(0.5, F, 0.5), rest, true, 0f, false);
        JumpDynamics.State sprint = new JumpDynamics.State(new Vector3(0.5, F, 0.5), rest, true, 0f, true);
        JumpDynamics.State sneak = new JumpDynamics.State(new Vector3(0.5, F, 0.5), rest, true, 0f, false, true);
        JumpDynamics.StepResult rw = JumpDynamics.step(P, cw, body, walk, in, 80);
        JumpDynamics.StepResult rs = JumpDynamics.step(P, cw, body, sprint, in, 80);
        JumpDynamics.StepResult rn = JumpDynamics.step(P, cw, body, sneak, in, 80);
        assertTrue(rw.ok() && rs.ok() && rn.ok());
        double walkVz = rw.state().velocity().z();
        assertTrue(walkVz > 0.01, "walk must move +Z: " + walkVz);
        assertEquals(1.3, rs.state().velocity().z() / walkVz, 1e-9, "sprint ground speed factor 1.3");
        assertEquals(0.3, rn.state().velocity().z() / walkVz, 1e-9, "sneak ground speed factor 0.3");
        assertFalse(rs.state().sneaking());
        assertTrue(rs.state().sprinting());
        assertTrue(rn.state().sneaking());
        assertFalse(rn.state().sprinting());
        // neutral compatibility constructor (15 args): mode factors are 1.0 / disabled
        MotionParameters neutral = new MotionParameters(P.gravity(), P.verticalDrag(), P.horizontalDrag(),
                P.groundSlipperiness(), P.groundSpeed(), P.groundSpeedFactor(), P.airSpeed(), P.sprintAirSpeed(),
                P.jumpVelocity(), P.sprintJumpBoost(), P.stepHeight(), P.velocityMultiplier(),
                P.velocityZeroThreshold(), P.inputScale(), P.jumpCooldownTicks());
        assertEquals(1.0, neutral.sprintGroundSpeedFactor());
        assertEquals(1.0, neutral.sneakGroundSpeedFactor());
        assertEquals(0.0, neutral.sneakEdgeBackOff());
        JumpDynamics.StepResult rnNeutral = JumpDynamics.step(neutral, cw, body, sneak, in, 80);
        assertTrue(rnNeutral.ok());
        assertEquals(bits(walkVz), bits(rnNeutral.state().velocity().z()),
                "neutral 15-arg constructor keeps the pre-SPRINT/SNEAK behaviour");
    }

    @Test
    void sneakStopsAtEdgeWhileWalkingFallsOff() {
        CollisionWorld cw = new CollisionWorld(platformEdge());
        BoxShape body = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        Vector3 rest = JumpDynamics.restVelocity(P);
        // yaw -90 => forward input is +X (walk straight off the +X edge)
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1.0, 0.0, false);
        JumpDynamics.State walk = new JumpDynamics.State(new Vector3(0.5, F, 0.5), rest, true, -90f, false);
        JumpDynamics.State sneak = new JumpDynamics.State(new Vector3(0.5, F, 0.5), rest, true, -90f, false, true);
        double walkY = F, sneakY = F, sneakX = 0.5;
        boolean walkLeftGround = false, sneakLeftGround = false;
        for (int t = 0; t < 80; t++) {
            JumpDynamics.StepResult rw = JumpDynamics.step(P, cw, body, walk, in, 80);
            assertTrue(rw.ok(), "walk step: " + rw.reason());
            walk = rw.state();
            walkY = walk.position().y();
            if (!walk.onGround()) walkLeftGround = true;
            JumpDynamics.StepResult rn = JumpDynamics.step(P, cw, body, sneak, in, 80);
            assertTrue(rn.ok(), "sneak step: " + rn.reason());
            sneak = rn.state();
            sneakY = sneak.position().y();
            sneakX = sneak.position().x();
            if (!sneak.onGround()) sneakLeftGround = true;
        }
        assertTrue(walkLeftGround || walkY < F - 0.05, "non-sneaking walk must fall off the edge: y=" + walkY);
        assertFalse(sneakLeftGround, "sneaking must never leave the ground");
        assertEquals(F, sneakY, "sneaking must stay at the platform height");
        assertTrue(sneakX <= 1.31, "sneaking must stop at the platform edge: x=" + sneakX);
        assertTrue(sneakX > 1.0, "sneaking should let the body overhang up to the edge: x=" + sneakX);
        assertEquals(0.0, sneak.velocity().x(), 0.0, "the backed-off axis velocity is zeroed x=" + sneakX);
    }

    @Test
    void generatorAndVerifierSupportSprintAndSneakModes() {
        EnvironmentSnapshot snap = flat();
        CollisionWorld cw = new CollisionWorld(snap);
        Vector3 from = new Vector3(0.5, F, 0.5);
        Vector3 to = new Vector3(2.5, F, 0.5);
        ActionGenerator walkGen = new ActionGenerator(profile(snap, MovementMode.WALK), cw);
        ActionGenerator sprintGen = new ActionGenerator(profile(snap, MovementMode.SPRINT), cw);
        ActionGenerator sneakGen = new ActionGenerator(profile(snap, MovementMode.SNEAK), cw);
        ActionGenerator.Result walk = walkGen.generate(from, to, false, MovementMode.WALK);
        ActionGenerator.Result sprint = sprintGen.generate(from, to, false, MovementMode.SPRINT);
        ActionGenerator.Result sneak = sneakGen.generate(from, to, false, MovementMode.SNEAK);
        assertTrue(walk.ok(), "walk: " + walk.reason());
        assertTrue(sprint.ok(), "sprint: " + sprint.reason());
        assertTrue(sneak.ok(), "sneak: " + sneak.reason());
        assertEquals("SPRINT", sprint.action().params().get("mode"));
        assertEquals("SNEAK", sneak.action().params().get("mode"));
        assertNull(walk.action().params().get("mode"), "WALK action params stay unchanged");
        assertTrue(sprint.action().ticks() < walk.action().ticks(),
                "sprint must reach the target faster: sprint=" + sprint.action().ticks() + " walk=" + walk.action().ticks());
        assertTrue(sneak.action().ticks() > walk.action().ticks(),
                "sneak must be slower: sneak=" + sneak.action().ticks() + " walk=" + walk.action().ticks());
        // the verifier replays with the recorded mode and accepts all three
        assertEquals(ActionTrajectoryVerifier.Status.VALID,
                new ActionTrajectoryVerifier(cw, profile(snap, MovementMode.WALK)).verify(walk.action()).status());
        assertEquals(ActionTrajectoryVerifier.Status.VALID,
                new ActionTrajectoryVerifier(cw, profile(snap, MovementMode.SPRINT)).verify(sprint.action()).status());
        assertEquals(ActionTrajectoryVerifier.Status.VALID,
                new ActionTrajectoryVerifier(cw, profile(snap, MovementMode.SNEAK)).verify(sneak.action()).status());
        // unsupported modes are rejected explicitly
        ActionGenerator.Result swim = walkGen.generate(from, to, false, MovementMode.SWIM);
        assertFalse(swim.ok());
        assertTrue(swim.reason().contains("unsupported movement mode"));
        // ActionMotionChecker mode is exposed and used
        ActionMotionChecker checker = new ActionMotionChecker(cw, profile(snap, MovementMode.SPRINT), false, MovementMode.SPRINT);
        assertEquals(MovementMode.SPRINT, checker.mode());
        var mc = checker.check(from, to);
        assertTrue(mc.allowed());
        assertEquals("SPRINT", mc.action().params().get("mode"));
    }

    @Test
    void sneakProfileFitsUnderLowCeilingWhileStandingDoesNot() {
        EnvironmentSnapshot snap = lowTunnel();
        CollisionWorld cw = new CollisionWorld(snap);
        Vector3 from = new Vector3(0.5, F, 0.5);
        Vector3 to = new Vector3(1.5, F, 0.5);
        ActionGenerator standing = new ActionGenerator(profile(snap, MovementMode.WALK), cw);
        ActionGenerator crouched = new ActionGenerator(profile(snap, MovementMode.SNEAK), cw);
        ActionGenerator.Result standRes = standing.generate(from, to, false, MovementMode.WALK);
        ActionGenerator.Result sneakRes = crouched.generate(from, to, false, MovementMode.SNEAK);
        assertFalse(standRes.ok(), "standing 1.8 body overlaps the 65.5 ceiling");
        assertTrue(sneakRes.ok(), "crouched 1.5 body fits under the ceiling: " + sneakRes.reason());
        assertEquals("SNEAK", sneakRes.action().params().get("mode"));
    }

    private static void assertNull(Object o, String msg) {
        org.junit.jupiter.api.Assertions.assertNull(o, msg);
    }
}
