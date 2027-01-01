package io.geopath3d.api.goal;

import io.geopath3d.action.MotionParameters;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class GoalResolverTest {
    private static final double FLOOR_TOP = 0.0;

    private static final class Env {
        final List<CollisionObject> objects = new ArrayList<>();
        long nextId = 1;

        Env floor() {
            box(-8, -1, -8, 8, FLOOR_TOP, 8);
            return this;
        }

        Env box(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            objects.add(new CollisionObject(nextId++, new BoxShape(AABB.of(minX, minY, minZ, maxX, maxY, maxZ)),
                    Transform3D.IDENTITY));
            return this;
        }

        EnvironmentSnapshot snapshot(long revision) {
            return new EnvironmentSnapshot(revision, objects, AABB.of(-16, -4, -16, 16, 16, 16));
        }
    }

    private static PlayerState player(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static MovementProfile profile(PlayerState state) {
        return MinecraftPlayerProfiles.fromState(state, MotionParameters.minecraftDefaults());
    }

    private static GoalContext context(EnvironmentSnapshot snapshot, PlayerState state, float yaw) {
        return new GoalContext(snapshot, state, yaw, 12L, Map.of(), profile(state), 4.5, 1.62);
    }

    private static GoalResolver resolver() { return new GoalResolver(ContactPolicy.ALLOW_TOUCHING); }

    @Test
    void worldPositionResolvesExactStandablePointAndRefusesBlockedOrOutOfBounds() {
        EnvironmentSnapshot snapshot = new Env().floor().box(5, 0, 5, 6, 1, 6).snapshot(7);
        GoalResolver r = resolver();

        GoalResolution ok = r.resolve(new GoalSpec.WorldPosition(new Vector3(2, 0, 3)),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, ok.status());
        assertEquals(new Vector3(2, 0, 3), ok.best().feetPosition());
        assertTrue(ok.best().horizontalTolerance() >= 0);
        assertEquals(java.util.Set.of(io.geopath3d.api.MovementMode.WALK), ok.requiredModes());

        GoalResolution blocked = r.resolve(new GoalSpec.WorldPosition(new Vector3(5.5, 0, 5.5)),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.GOAL_BLOCKED, blocked.status());

        GoalResolution noSupport = r.resolve(new GoalSpec.WorldPosition(new Vector3(2, 3, 2)),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.UNREACHABLE, noSupport.status());

        GoalResolution outOfBounds = r.resolve(new GoalSpec.WorldPosition(new Vector3(100, 0, 0)),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.UNLOADED, outOfBounds.status());
    }

    @Test
    void unsupportedPlayerStateIsRefused() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot(1);
        PlayerState inWater = PlayerState.ofMinecraftFeet(0, 0, 0, 0.6, 1.8, true, true, false, false, false, false);
        GoalContext ctx = new GoalContext(snapshot, inWater, 0f, 12L, Map.of(),
                MinecraftPlayerProfiles.standing(), 4.5, 1.62);
        GoalResolution res = resolver().resolve(new GoalSpec.WorldPosition(new Vector3(1, 0, 0)), ctx);
        assertEquals(GoalResolution.Status.UNSUPPORTED, res.status());
    }

    @Test
    void blockCenterResolvesTopFaceAndRefusesAirBlock() {
        EnvironmentSnapshot snapshot = new Env().floor().box(3, 0, 3, 4, 1, 4).snapshot(1);
        GoalResolver r = resolver();
        GoalResolution onBlock = r.resolve(new GoalSpec.BlockCenter(3, 0, 3),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, onBlock.status());
        assertEquals(new Vector3(3.5, 1.0, 3.5), onBlock.best().feetPosition());

        GoalResolution air = r.resolve(new GoalSpec.BlockCenter(2, 0, 2),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.UNREACHABLE, air.status());
    }

    @Test
    void blockCornerAndEdgeResolveNearbyStandablePositions() {
        EnvironmentSnapshot snapshot = new Env().floor().box(3, 0, 3, 4, 1, 4).snapshot(1);
        GoalResolver r = resolver();
        // top corner at (4,1,4): corner bits x=max, y=max, z=max -> 7
        GoalResolution corner = r.resolve(new GoalSpec.BlockCorner(3, 0, 3, 7),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, corner.status());
        assertFalse(corner.candidates().isEmpty());
        for (ResolvedGoal c : corner.candidates()) {
            assertTrue(c.feetPosition().horizontalDistance() <= 8);
            assertTrue(Math.abs(c.feetPosition().y() - 1.0) <= 1e-9);
            assertTrue(c.feetPosition().distance(new Vector3(4, 1, 4)) <= 0.5 + 1e-9);
        }

        // top edge along X at y=max(1), z=max(1): axis=0, fixedBits=0b11
        GoalResolution edge = r.resolve(new GoalSpec.BlockEdge(3, 0, 3, 0, 3),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, edge.status());
        for (ResolvedGoal c : edge.candidates()) {
            assertTrue(Math.abs(c.feetPosition().y() - 1.0) <= 1e-9);
            assertTrue(c.feetPosition().x() >= 2.5 && c.feetPosition().x() <= 4.5);
            assertTrue(c.feetPosition().z() >= 3.5 && c.feetPosition().z() <= 4.5);
        }
    }

    @Test
    void blockFaceAndSurfacePointComputeOrientationFromEyeToTargetAndRequireLineOfSight() {
        EnvironmentSnapshot snapshot = new Env().floor().box(3, 0, 3, 4, 2, 4).snapshot(1);
        GoalResolver r = resolver();
        // west face x=3, point y=1, z=3.5
        GoalResolution face = r.resolve(new GoalSpec.BlockFace(3, 0, 3, Direction.WEST, 0.5, 0.5),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, face.status());
        ResolvedGoal best = face.best();
        assertTrue(best.hasOrientation());
        // eye is at (feet.x, 1.62, feet.z); target is west of the player so yaw ~ +90 (looking -X)
        Vector3 eye = new Vector3(best.feetPosition().x(), best.feetPosition().y() + 1.62, best.feetPosition().z());
        // WEST face: x = bx, y = by + v, z = bz + u -> (3, 0.5, 3.5)
        Vector3 target = new Vector3(3.0, 0.5, 3.5);
        assertTrue(eye.distance(target) <= 4.5 + 1e-9);
        assertEquals(GoalResolver.yawTo(eye, target), best.yawDegrees(), 1e-3f);
        assertEquals(GoalResolver.pitchTo(eye, target), best.pitchDegrees(), 1e-3f);
        assertTrue(face.requiredModes().contains(io.geopath3d.api.MovementMode.LOOK_AT));

        GoalResolution surface = r.resolve(new GoalSpec.SurfacePoint(3, 0, 3, Direction.WEST, 0.5, 0.25),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.RESOLVED, surface.status());
        assertTrue(surface.best().hasOrientation());

        // no reachable stand point with a 0.5 block interaction reach -> refused
        GoalContext tinyReach = new GoalContext(snapshot, player(0, 0, 0), 0f, 12L, Map.of(),
                profile(player(0, 0, 0)), 0.5, 1.62);
        GoalResolution refused = r.resolve(new GoalSpec.BlockFace(3, 0, 3, Direction.WEST, 0.5, 0.5), tinyReach);
        assertEquals(GoalResolution.Status.GOAL_BLOCKED, refused.status());
    }

    @Test
    void lineOfSightBlocksFaceBehindWall() {
        // target block face is enclosed by a wall so no candidate can see it
        EnvironmentSnapshot snapshot = new Env().floor()
                .box(3, 0, 3, 4, 2, 4)          // target block
                .box(2, 0, 2, 3, 3, 5)          // wall directly west of target face
                .box(4, 0, 2, 5, 3, 5)          // wall east
                .box(2, 0, 2, 5, 3, 3)          // wall north
                .box(2, 0, 4, 5, 3, 5)          // wall south
                .snapshot(1);
        GoalResolution res = resolver().resolve(new GoalSpec.BlockFace(3, 0, 3, Direction.WEST, 0.5, 0.5),
                context(snapshot, player(0, 0, 0), 0f));
        assertEquals(GoalResolution.Status.GOAL_BLOCKED, res.status());
    }

    @Test
    void relativePositionUsesWorldOrYawLocalOffsets() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot(1);
        GoalResolver r = resolver();
        GoalContext ctx = context(snapshot, player(0, 0, 0), 0f);

        GoalResolution world = r.resolve(new GoalSpec.RelativePosition(2, 0, 1, false), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, world.status());
        assertEquals(new Vector3(2, 0, 1), world.best().feetPosition());

        // yaw 0 faces +Z, right is -X: local (right=1, forward=2) -> (-1, 0, 2)
        GoalResolution local = r.resolve(new GoalSpec.RelativePosition(1, 0, 2, true), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, local.status());
        assertEquals(new Vector3(-1, 0, 2), local.best().feetPosition());

        // yaw 90 faces -X, forward=2 -> (-2, 0, 0)
        GoalContext yaw90 = context(snapshot, player(0, 0, 0), 90f);
        GoalResolution rotated = r.resolve(new GoalSpec.RelativePosition(0, 0, 2, true), yaw90);
        assertEquals(GoalResolution.Status.RESOLVED, rotated.status());
        assertTrue(rotated.best().feetPosition().distance(new Vector3(-2, 0, 0)) < 1e-9,
                "feet=" + rotated.best().feetPosition());
    }

    @Test
    void entityPositionUsesPredictionAndRefusesMissingOrExpiredEntity() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot(1);
        EntityObservation obs = new EntityObservation(5L, "zombie", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(4, 0, 4), new Vector3(0.1, 0, 0), 10L, "world-1", "overworld", 20L, 0.05);
        GoalContext ctx = context(snapshot, player(0, 0, 0), 0f).withEntities(Map.of(5L, obs));
        GoalResolution res = resolver().resolve(new GoalSpec.EntityPosition(5L, 2.0), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, res.status());
        for (ResolvedGoal c : res.candidates()) {
            double dist = Math.hypot(c.feetPosition().x() - (4 + 0.1 * 2), c.feetPosition().z() - 4);
            assertEquals(2.0, dist, 0.02);
            assertTrue(c.hasOrientation());
        }

        GoalContext expired = new GoalContext(snapshot, player(0, 0, 0), 0f, 30L, Map.of(5L, obs),
                profile(player(0, 0, 0)), 4.5, 1.62);
        assertEquals(GoalResolution.Status.UNKNOWN_ENTITY,
                resolver().resolve(new GoalSpec.EntityPosition(5L, 2.0), expired).status());
        assertEquals(GoalResolution.Status.UNKNOWN_ENTITY,
                resolver().resolve(new GoalSpec.EntityPosition(9L, 2.0), ctx).status());
    }

    @Test
    void regionAndCustomGeometryResolveStandableCandidates() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot(1);
        GoalResolver r = resolver();
        GoalContext ctx = context(snapshot, player(0, 0, 0), 0f);

        GoalResolution region = r.resolve(new GoalSpec.RegionGoal(AABB.of(-2, 0, -2, 2, 0, 2)), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, region.status());
        assertFalse(region.candidates().isEmpty());
        for (ResolvedGoal c : region.candidates()) {
            assertTrue(c.feetPosition().x() >= -2 - 1e-9 && c.feetPosition().x() <= 2 + 1e-9);
            assertTrue(c.feetPosition().z() >= -2 - 1e-9 && c.feetPosition().z() <= 2 + 1e-9);
        }

        GoalResolution airRegion = r.resolve(new GoalSpec.RegionGoal(AABB.of(-2, 5, -2, 2, 5, 2)), ctx);
        assertEquals(GoalResolution.Status.GOAL_BLOCKED, airRegion.status());

        GoalResolution custom = r.resolve(new GoalSpec.CustomGeometry(List.of(new Vector3(2, 0, 2),
                new Vector3(-3, 0, 1))), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, custom.status());
        assertFalse(custom.candidates().isEmpty());
        for (ResolvedGoal c : custom.candidates()) {
            double d1 = c.feetPosition().distance(new Vector3(2, 0, 2));
            double d2 = c.feetPosition().distance(new Vector3(-3, 0, 1));
            assertTrue(Math.min(d1, d2) <= 0.5 + 1e-9);
        }
    }

    @Test
    void yawAndPitchConventionsMatchMinecraft() {
        Vector3 eye = new Vector3(0, 1.62, 0);
        assertEquals(0f, GoalResolver.yawTo(eye, new Vector3(0, 1.62, 5)), 1e-4f);
        assertEquals(-90f, GoalResolver.yawTo(eye, new Vector3(5, 1.62, 0)), 1e-4f);
        assertEquals(90f, GoalResolver.yawTo(eye, new Vector3(-5, 1.62, 0)), 1e-4f);
        assertEquals(180f, Math.abs(GoalResolver.yawTo(eye, new Vector3(0, 1.62, -5))), 1e-4f);
        assertTrue(Float.isNaN(GoalResolver.yawTo(eye, eye)));
        assertTrue(GoalResolver.pitchTo(eye, new Vector3(5, 0.62, 0)) > 0);
        assertTrue(GoalResolver.pitchTo(eye, new Vector3(5, 2.62, 0)) < 0);
        assertEquals(0f, GoalResolver.pitchTo(eye, new Vector3(5, 1.62, 0)), 1e-4f);
    }

    @Test
    void goalSpecValidationRejectsBadInputs() {
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.WorldPosition(null));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.WorldPosition(new Vector3(0, 0, 0), null, null, -1));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.BlockCorner(0, 0, 0, 8));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.BlockEdge(0, 0, 0, 3, 0));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.BlockFace(0, 0, 0, null, 0.5, 0.5));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.BlockFace(0, 0, 0, Direction.UP, 1.5, 0.5));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.EntityPosition(1, 0));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.RegionGoal(null));
        assertThrows(IllegalArgumentException.class, () -> new GoalSpec.CustomGeometry(List.of()));
        assertNotNull(new GoalSpec.WorldPosition(new Vector3(0, 0, 0)).type());
    }

    @Test
    void allIneligiblePlayerStatesAreUnsupportedForGoalResolution() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot(1);
        boolean[][] flags = {
                {true, false, false, false, false},
                {false, true, false, false, false},
                {false, false, true, false, false},
                {false, false, false, true, false},
                {false, false, false, false, true}
        };
        for (boolean[] f : flags) {
            PlayerState ineligible = PlayerState.ofMinecraftFeet(0, 0, 0, 0.6, 1.8,
                    true, f[0], f[1], f[2], f[3], f[4]);
            GoalContext ctx = new GoalContext(snapshot, ineligible, 0f, 12L, Map.of(),
                    MinecraftPlayerProfiles.standing(), 4.5, 1.62);
            GoalResolution res = resolver().resolve(new GoalSpec.WorldPosition(new Vector3(1, 0, 0)), ctx);
            assertEquals(GoalResolution.Status.UNSUPPORTED, res.status(),
                    "must be UNSUPPORTED for " + java.util.Arrays.toString(f));
        }
    }
}
