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

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-46: SNEAK / SPRINT engine-side boundary tests backing the mc-ai real-client probes.
 * Covers sneak edge protection in every direction + disabled back-off, exact 1.5 clearance
 * boundaries, WALK/SPRINT/SNEAK factors/profile consistency, sneak-cancels-sprint, sprint jump
 * boost isolation, and replay/mode tamper rejection.
 */
class SprintSneakBoundaryTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final BoxShape BODY = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));

    private static EnvironmentSnapshot floor() {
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

    private static EnvironmentSnapshot platform() {
        List<CollisionObject> objs = List.of(
                new CollisionObject(1, new BoxShape(AABB.of(0, 63, 0, 1, 64, 1)), Transform3D.IDENTITY));
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        surf.put(SurfacePropertyMap.pack(0, 63, 0), SurfaceProperties.defaultSurface());
        for (int y = 64; y <= 69; y++) surf.put(SurfacePropertyMap.pack(0, y, 0), SurfaceProperties.defaultSurface());
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 62, -2, 3, 70, 3), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot tunnel(double ceilingBottom) {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -3; x <= 3; x++) for (int z = -3; z <= 3; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 69; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(-3, ceilingBottom, -3, 4, 66, 4)), Transform3D.IDENTITY));
        return new EnvironmentSnapshot(1, objs, AABB.of(-4, 62, -4, 5, 70, 5), new SurfacePropertyMap(surf));
    }

    private static PlayerState state() {
        return PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static MovementProfile profile(EnvironmentSnapshot snap, MovementMode mode) {
        return MinecraftPlayerProfiles.fromStateForMode(state(), P, new SnapshotMotionQuery(snap), true, mode);
    }

    @Test
    void sneakStaysOnPlatformInEveryDirectionAndDiagonal() {
        CollisionWorld cw = new CollisionWorld(platform());
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1.0, 0.0, false);
        for (float yaw : new float[]{-90f, 90f, 0f, 180f, -45f, 45f, -135f, 135f}) {
            JumpDynamics.State sneak = new JumpDynamics.State(new Vector3(0.5, F, 0.5),
                    JumpDynamics.restVelocity(P), true, yaw, false, true);
            for (int t = 0; t < 80; t++) {
                JumpDynamics.StepResult r = JumpDynamics.step(P, cw, BODY, sneak, in, 80);
                assertTrue(r.ok(), "yaw " + yaw + " tick " + t + ": " + r.reason());
                sneak = r.state();
                assertTrue(sneak.onGround(), "sneaking left the ground at yaw " + yaw + " tick " + t);
                assertEquals(F, sneak.position().y(), 0.0, "sneaking fell at yaw " + yaw);
                assertTrue(Math.abs(sneak.position().x() - 0.5) <= 0.81,
                        "x overhang too large at yaw " + yaw + ": " + sneak.position().x());
                assertTrue(Math.abs(sneak.position().z() - 0.5) <= 0.81,
                        "z overhang too large at yaw " + yaw + ": " + sneak.position().z());
            }
            assertEquals(0.0, sneak.velocity().x(), 1e-8);
            assertEquals(0.0, sneak.velocity().z(), 1e-8);
        }
    }

    @Test
    void sneakEdgeBackOffZeroDisablesProtectionAndFalls() {
        MotionParameters noProtection = P.withSneakEdgeBackOff(0.0);
        CollisionWorld cw = new CollisionWorld(platform());
        JumpDynamics.State sneak = new JumpDynamics.State(new Vector3(0.5, F, 0.5),
                JumpDynamics.restVelocity(noProtection), true, -90f, false, true);
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1.0, 0.0, false);
        boolean leftGround = false;
        double y = F;
        for (int t = 0; t < 80; t++) {
            JumpDynamics.StepResult r = JumpDynamics.step(noProtection, cw, BODY, sneak, in, 80);
            assertTrue(r.ok(), r.reason());
            sneak = r.state();
            if (!sneak.onGround()) leftGround = true;
            y = sneak.position().y();
        }
        assertTrue(leftGround || y < F - 0.05,
                "with sneakEdgeBackOff=0 the sneak body must walk off the edge: y=" + y);
    }

    @Test
    void clearanceBoundariesAroundOnePointFive() {
        // profile shape consistency: SNEAK is 1.5 high, WALK/SPRINT keep captured 1.8 height.
        EnvironmentSnapshot flat = floor();
        MovementProfile sneakProfile = profile(flat, MovementMode.SNEAK);
        MovementProfile walkProfile = profile(flat, MovementMode.WALK);
        MovementProfile sprintProfile = profile(flat, MovementMode.SPRINT);
        assertEquals(MinecraftPlayerProfiles.SNEAK_HEIGHT, 1.5);
        assertEquals(1.5, sneakProfile.collisionShape().worldBounds(Transform3D.IDENTITY).maxY(), 0.0);
        assertEquals(1.8, walkProfile.collisionShape().worldBounds(Transform3D.IDENTITY).maxY(), 0.0);
        assertEquals(1.8, sprintProfile.collisionShape().worldBounds(Transform3D.IDENTITY).maxY(), 0.0);
        assertEquals(MinecraftPlayerProfiles.WIDTH,
                walkProfile.collisionShape().worldBounds(Transform3D.IDENTITY).maxX()
                        - walkProfile.collisionShape().worldBounds(Transform3D.IDENTITY).minX(), 1e-12);

        EnvironmentSnapshot exact = tunnel(65.5);
        assertTrue(new ActionGenerator(profile(exact, MovementMode.SNEAK), new CollisionWorld(exact))
                        .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.SNEAK).ok(),
                "1.5-high body must fit a clearance of exactly 1.5");
        EnvironmentSnapshot tooLow = tunnel(65.49);
        assertFalse(new ActionGenerator(profile(tooLow, MovementMode.SNEAK), new CollisionWorld(tooLow))
                        .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.SNEAK).ok(),
                "1.5-high body must not fit a clearance of 1.49");
        EnvironmentSnapshot roomy = tunnel(65.51);
        assertTrue(new ActionGenerator(profile(roomy, MovementMode.SNEAK), new CollisionWorld(roomy))
                        .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.SNEAK).ok(),
                "1.5-high body fits a 1.51 clearance");
        assertFalse(new ActionGenerator(profile(exact, MovementMode.WALK), new CollisionWorld(exact))
                        .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.WALK).ok(),
                "1.8-high standing body must not fit a 1.5 clearance");
    }

    @Test
    void speedFactorsProfilesAndWithMethodsStayConsistent() {
        EnvironmentSnapshot flat = floor();
        CollisionWorld cw = new CollisionWorld(flat);
        JumpDynamics.TickInput in = new JumpDynamics.TickInput(1.0, 0.0, false);
        JumpDynamics.State walk = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, false);
        JumpDynamics.State sprint = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, true);
        JumpDynamics.State sneak = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, false, true);
        double walkV = JumpDynamics.step(P, cw, BODY, walk, in, 80).state().velocity().z();
        double sprintV = JumpDynamics.step(P, cw, BODY, sprint, in, 80).state().velocity().z();
        double sneakV = JumpDynamics.step(P, cw, BODY, sneak, in, 80).state().velocity().z();
        assertEquals(1.3, sprintV / walkV, 1e-12);
        assertEquals(0.3, sneakV / walkV, 1e-12);
        // with* copy helpers must keep every new field
        MotionParameters copied = P.withSlipperiness(0.8).withStepHeight(0.7)
                .withJumpVelocity(0.5).withVelocityZeroThreshold(0.01);
        assertEquals(1.3, copied.sprintGroundSpeedFactor(), 0.0);
        assertEquals(0.3, copied.sneakGroundSpeedFactor(), 0.0);
        assertEquals(0.05, copied.sneakEdgeBackOff(), 0.0);
        MotionParameters neutral = new MotionParameters(P.gravity(), P.verticalDrag(), P.horizontalDrag(),
                P.groundSlipperiness(), P.groundSpeed(), P.groundSpeedFactor(), P.airSpeed(), P.sprintAirSpeed(),
                P.jumpVelocity(), P.sprintJumpBoost(), P.stepHeight(), P.velocityMultiplier(),
                P.velocityZeroThreshold(), P.inputScale(), P.jumpCooldownTicks());
        assertEquals(1.0, neutral.sprintGroundSpeedFactor(), 0.0);
        assertEquals(1.0, neutral.sneakGroundSpeedFactor(), 0.0);
        assertEquals(0.0, neutral.sneakEdgeBackOff(), 0.0);
        // profiles built per mode carry the caller's motion parameters unchanged
        for (MovementMode mode : new MovementMode[]{MovementMode.WALK, MovementMode.SPRINT, MovementMode.SNEAK}) {
            MovementProfile prof = profile(flat, mode);
            assertSame(P, prof.motion(), "profile must carry the supplied motion parameters for " + mode);
        }
        // ActionGenerator modes use the same factors and record the mode parameter
        ActionGenerator walkGen = new ActionGenerator(profile(flat, MovementMode.WALK), cw);
        ActionGenerator sprintGen = new ActionGenerator(profile(flat, MovementMode.SPRINT), cw);
        ActionGenerator sneakGen = new ActionGenerator(profile(flat, MovementMode.SNEAK), cw);
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(2.5, F, 0.5);
        Action aW = walkGen.generate(from, to, false, MovementMode.WALK).action();
        Action aS = sprintGen.generate(from, to, false, MovementMode.SPRINT).action();
        Action aN = sneakGen.generate(from, to, false, MovementMode.SNEAK).action();
        assertNotNull(aW);
        assertNotNull(aS);
        assertNotNull(aN);
        assertFalse(aW.params().containsKey("mode"), "WALK params stay mode-free");
        assertEquals("SPRINT", aS.params().get("mode"));
        assertEquals("SNEAK", aN.params().get("mode"));
        assertTrue(aS.ticks() < aW.ticks(), "sprint ticks " + aS.ticks() + " < walk " + aW.ticks());
        assertTrue(aN.ticks() > aW.ticks(), "sneak ticks " + aN.ticks() + " > walk " + aW.ticks());
    }

    @Test
    void sneakingCancelsSprintAndSprintJumpBoostIsIsolated() {
        EnvironmentSnapshot flat = floor();
        CollisionWorld cw = new CollisionWorld(flat);
        JumpDynamics.State sneakOnly = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, false, true);
        JumpDynamics.State both = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, true, true);
        JumpDynamics.State sprintOnly = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, true, false);
        JumpDynamics.TickInput jump = new JumpDynamics.TickInput(1.0, 0.0, true);
        var rSneak = JumpDynamics.step(P, cw, BODY, sneakOnly, jump, 80);
        var rBoth = JumpDynamics.step(P, cw, BODY, both, jump, 80);
        var rSprint = JumpDynamics.step(P, cw, BODY, sprintOnly, jump, 80);
        assertTrue(rSneak.ok() && rBoth.ok() && rSprint.ok());
        assertEquals(rSneak.adjustedDelta().x(), rBoth.adjustedDelta().x(), 0.0,
                "sneaking must cancel sprint input speed when both flags are set");
        assertEquals(rSneak.state().velocity().x(), rBoth.state().velocity().x(), 0.0);
        assertEquals(rSneak.state().velocity().z(), rBoth.state().velocity().z(), 0.0);
        assertTrue(rSprint.state().velocity().z() > rSneak.state().velocity().z(),
                "sprint jump must carry the sprint-jump boost, sneak must not");
    }

    @Test
    void verifierRejectsModeTamperingAndUnknownMode() {
        EnvironmentSnapshot flat = floor();
        CollisionWorld cw = new CollisionWorld(flat);
        ActionGenerator sneakGen = new ActionGenerator(profile(flat, MovementMode.SNEAK), cw);
        var res = sneakGen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.SNEAK);
        assertTrue(res.ok(), res.reason());
        Action orig = res.action();
        for (String bad : new String[]{"WALK", "SPRINT", "BOGUS"}) {
            Map<String, String> params = new LinkedHashMap<>(orig.params());
            params.put("mode", bad);
            Action tampered = new Action(orig.kind(), orig.start(), orig.end(), orig.ticks(),
                    orig.initialVelocity(), orig.terminalVelocity(), orig.startState(), orig.endState(),
                    orig.trajectory(), params, orig.cost());
            assertEquals(ActionTrajectoryVerifier.Status.INVALID,
                    new ActionTrajectoryVerifier(cw, profile(flat, MovementMode.SNEAK)).verify(tampered).status(),
                    "tampered mode " + bad + " must be rejected by replay");
        }
        // a SNEAK trajectory verified with the 1.8 standing profile under a 1.5 ceiling is invalid
        EnvironmentSnapshot low = tunnel(65.5);
        CollisionWorld lowCw = new CollisionWorld(low);
        var sneakLow = new ActionGenerator(profile(low, MovementMode.SNEAK), lowCw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false, MovementMode.SNEAK);
        assertTrue(sneakLow.ok(), sneakLow.reason());
        assertEquals(ActionTrajectoryVerifier.Status.VALID,
                new ActionTrajectoryVerifier(lowCw, profile(low, MovementMode.SNEAK)).verify(sneakLow.action()).status());
        assertEquals(ActionTrajectoryVerifier.Status.INVALID,
                new ActionTrajectoryVerifier(lowCw, profile(low, MovementMode.WALK)).verify(sneakLow.action()).status());
    }

    @Test
    void actionMotionCheckerRejectsUnsupportedMode() {
        EnvironmentSnapshot flat = floor();
        CollisionWorld cw = new CollisionWorld(flat);
        MovementProfile prof = profile(flat, MovementMode.WALK);
        for (MovementMode bad : new MovementMode[]{MovementMode.SWIM, MovementMode.CLIMB, MovementMode.STEP_UP}) {
            assertThrows(IllegalArgumentException.class,
                    () -> new ActionMotionChecker(cw, prof, true, bad),
                    "ActionMotionChecker must reject unsupported mode " + bad + " instead of silently rejecting all edges");
        }
        assertEquals(MovementMode.WALK, new ActionMotionChecker(cw, prof).mode());
    }

    @Test
    void fromStateForModeRejectsNullMode() {
        EnvironmentSnapshot flat = floor();
        assertThrows(IllegalArgumentException.class,
                () -> MinecraftPlayerProfiles.fromStateForMode(state(), P, new SnapshotMotionQuery(flat), true, null));
    }
}
