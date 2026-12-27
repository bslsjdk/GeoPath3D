package io.geopath3d.interaction;

import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.BlockPos;
import io.geopath3d.api.goal.Direction;
import io.geopath3d.api.goal.GoalContext;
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
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class InteractionPlannerTest {
    private static final class Env {
        final List<CollisionObject> objects = new ArrayList<>();
        long nextId = 1;

        Env floor() { box(-8, -1, -8, 8, 0, 8); return this; }

        Env box(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            objects.add(new CollisionObject(nextId++, new BoxShape(AABB.of(minX, minY, minZ, maxX, maxY, maxZ)),
                    Transform3D.IDENTITY));
            return this;
        }

        EnvironmentSnapshot snapshot() {
            return new EnvironmentSnapshot(1, objects, AABB.of(-16, -4, -16, 16, 16, 16));
        }
    }

    private static PlayerState player(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static GoalContext context(EnvironmentSnapshot snapshot, PlayerState state) {
        MovementProfile profile = MinecraftPlayerProfiles.fromState(state, MotionParameters.minecraftDefaults());
        return new GoalContext(snapshot, state, 0f, 12L, Map.of(), profile, 4.5, 1.62);
    }

    private static InteractionPlanner planner() { return new InteractionPlanner(ContactPolicy.ALLOW_TOUCHING); }

    @Test
    void placePlanChecksTargetCellSupportAndStands() {
        EnvironmentSnapshot snapshot = new Env().floor().box(2, 0, 2, 3, 1, 3).snapshot();
        GoalContext ctx = context(snapshot, player(0, 0, 0));
        PlaceRequest req = new PlaceRequest(new BlockDescriptor("minecraft:stone"), 2, 0, 2,
                Direction.UP, 0.5, 0.5, 40);
        PlacePlan plan = planner().planPlace(req, ctx);
        assertEquals(InteractionStatus.OK, plan.status());
        assertTrue(plan.executable());
        assertFalse(plan.stands().isEmpty());
        Verification v = plan.verification();
        assertEquals(VerifyMethod.BLOCK_CHANGED, v.verifyMethod());
        assertEquals(new BlockPos(2, 1, 2), v.blockPos());
        assertEquals("minecraft:stone", v.expectedState());
        assertEquals(40, v.timeoutTicks());
        for (InteractionStand stand : plan.stands()) {
            assertTrue(stand.eyeDistance() <= 4.5 + 1e-9);
            assertTrue(Float.isFinite(stand.yawDegrees()) && Float.isFinite(stand.pitchDegrees()));
        }
    }

    @Test
    void placeStandsNeverOverlapTheTargetCell() {
        // Vanilla refuses to place a block whose cell intersects the player's collision box, so
        // every stand candidate must keep the player box out of the target cell.
        EnvironmentSnapshot snapshot = new Env().floor().box(2, 0, 2, 3, 1, 3).snapshot();
        GoalContext ctx = context(snapshot, player(0, 0, 0));
        PlaceRequest req = new PlaceRequest(new BlockDescriptor("minecraft:stone"), 2, 0, 2,
                Direction.UP, 0.5, 0.5, 40);
        PlacePlan plan = planner().planPlace(req, ctx);
        assertEquals(InteractionStatus.OK, plan.status(), "diagnostics=" + plan.diagnostics());
        assertFalse(plan.stands().isEmpty());
        // target cell of clicked (2,0,2) face UP is (2,1,2)
        AABB targetCell = AABB.of(2, 1, 2, 3, 2, 3);
        for (InteractionStand stand : plan.stands()) {
            Vector3 f = stand.feetPosition();
            AABB box = AABB.of(f.x() - 0.3, f.y(), f.z() - 0.3, f.x() + 0.3, f.y() + 1.8, f.z() + 0.3);
            assertFalse(box.intersects(targetCell),
                    "stand " + f + " box overlaps the target cell");
            assertTrue(stand.eyeDistance() <= 4.5 + 1e-9);
        }
        // a wall-face placement (east face) targets the adjacent cell (3,0,2); the stand must not
        // overlap that cell either
        PlacePlan wall = planner().planPlace(new PlaceRequest(new BlockDescriptor("minecraft:stone"),
                2, 0, 2, Direction.EAST, 0.5, 0.5, 40), ctx);
        assertEquals(InteractionStatus.OK, wall.status(), "diagnostics=" + wall.diagnostics());
        AABB eastTarget = AABB.of(3, 0, 2, 4, 1, 3);
        for (InteractionStand stand : wall.stands()) {
            Vector3 f = stand.feetPosition();
            AABB box = AABB.of(f.x() - 0.3, f.y(), f.z() - 0.3, f.x() + 0.3, f.y() + 1.8, f.z() + 0.3);
            assertFalse(box.intersects(eastTarget), "stand " + f + " overlaps east target cell");
        }
    }

    @Test
    void placePlanRefusesOccupiedCellMissingSupportOutOfBoundsAndNoStand() {
        Env env = new Env().floor().box(2, 0, 2, 3, 1, 3).box(3, 0, 2, 4, 1, 3);
        EnvironmentSnapshot snapshot = env.snapshot();
        GoalContext ctx = context(snapshot, player(0, 0, 0));
        // east face of block (2,0,2) targets occupied cell (3,0,2)
        PlacePlan occupied = planner().planPlace(new PlaceRequest(new BlockDescriptor("minecraft:stone"),
                2, 0, 2, Direction.EAST, 0.5, 0.5, 40), ctx);
        assertEquals(InteractionStatus.BLOCKED, occupied.status());
        assertTrue(occupied.diagnostics().stream().anyMatch(d -> d.contains("not replaceable")));

        // clicking air has no supporting block
        PlacePlan noSupport = planner().planPlace(new PlaceRequest(new BlockDescriptor("minecraft:stone"),
                0, 5, 0, Direction.DOWN, 0.5, 0.5, 40), ctx);
        assertEquals(InteractionStatus.BLOCKED, noSupport.status());
        assertTrue(noSupport.diagnostics().stream().anyMatch(d -> d.contains("no collision shape")));

        PlacePlan outOfBounds = planner().planPlace(new PlaceRequest(new BlockDescriptor("minecraft:stone"),
                100, 0, 0, Direction.UP, 0.5, 0.5, 40), ctx);
        assertEquals(InteractionStatus.UNLOADED, outOfBounds.status());

        // enclose the clicked block so no stand with line of sight exists
        EnvironmentSnapshot boxed = new Env().floor()
                .box(2, 0, 2, 3, 1, 3)
                .box(1, 0, 1, 2, 4, 4).box(3, 0, 1, 4, 4, 4)
                .box(1, 0, 1, 4, 4, 2).box(1, 0, 3, 4, 4, 4)
                .snapshot();
        PlacePlan noStand = planner().planPlace(new PlaceRequest(new BlockDescriptor("minecraft:stone"),
                2, 0, 2, Direction.UP, 0.5, 0.5, 40), context(boxed, player(0, 0, 0)));
        assertEquals(InteractionStatus.UNREACHABLE, noStand.status());
    }

    @Test
    void breakPlanAndContainerPlanProduceStructuredVerification() {
        EnvironmentSnapshot snapshot = new Env().floor().box(2, 0, 2, 3, 1, 3).snapshot();
        GoalContext ctx = context(snapshot, player(0, 0, 0));

        BreakPlan breakPlan = planner().planBreak(new BreakRequest(2, 0, 2, "minecraft:air", 60), ctx);
        assertEquals(InteractionStatus.OK, breakPlan.status());
        assertTrue(breakPlan.executable());
        assertFalse(breakPlan.stands().isEmpty());
        assertEquals(VerifyMethod.BLOCK_CHANGED, breakPlan.verification().verifyMethod());
        assertEquals(new BlockPos(2, 0, 2), breakPlan.verification().blockPos());
        assertEquals("minecraft:air", breakPlan.verification().expectedState());
        assertEquals(60, breakPlan.verification().timeoutTicks());
        assertNull(breakPlan.target());

        BreakPlan airBreak = planner().planBreak(new BreakRequest(0, 4, 0, "minecraft:air", 60), ctx);
        assertEquals(InteractionStatus.BLOCKED, airBreak.status());
        BreakPlan outOfBounds = planner().planBreak(new BreakRequest(100, 0, 0, "minecraft:air", 60), ctx);
        assertEquals(InteractionStatus.UNLOADED, outOfBounds.status());

        BlockDescriptor chest = new BlockDescriptor("minecraft:chest", Map.of("facing", "north", "waterlogged", "false"));
        ContainerPlan container = planner().planContainer(new ContainerRequest(chest, 2, 0, 2,
                "minecraft:generic_9x3", 50), ctx);
        assertEquals(InteractionStatus.OK, container.status());
        assertTrue(container.executable());
        assertFalse(container.stands().isEmpty());
        assertEquals(VerifyMethod.SCREEN_OPENED, container.verification().verifyMethod());
        assertEquals(new BlockPos(2, 0, 2), container.verification().blockPos());
        assertEquals("minecraft:generic_9x3", container.verification().expectedScreen());
        assertEquals(chest, container.container());

        ContainerPlan noContainer = planner().planContainer(new ContainerRequest(chest, 0, 4, 0,
                "minecraft:generic_9x3", 50), ctx);
        assertEquals(InteractionStatus.BLOCKED, noContainer.status());
    }

    @Test
    void entityInteractionUsesObservationPredictionAndLineOfSight() {
        EnvironmentSnapshot snapshot = new Env().floor().snapshot();
        EntityObservation obs = new EntityObservation(5L, "zombie", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(3, 0, 3), new Vector3(0, 0, 0), 10L, "world-1", "overworld", 20L, 0.05);
        GoalContext ctx = context(snapshot, player(0, 0, 0)).withEntities(Map.of(5L, obs));

        EntityInteractPlan plan = planner().planEntityInteract(new EntityRequest(5L, "zombie", 45), ctx);
        assertEquals(InteractionStatus.OK, plan.status());
        assertTrue(plan.executable());
        assertFalse(plan.stands().isEmpty());
        assertEquals(5L, plan.entityId());
        assertEquals(VerifyMethod.ENTITY_INTERACTED, plan.verification().verifyMethod());
        assertEquals("zombie", plan.verification().expectedState());
        assertNull(plan.verification().blockPos());
        for (InteractionStand stand : plan.stands()) {
            assertTrue(stand.eyeDistance() <= 4.5 + 1e-9);
            assertTrue(Float.isFinite(stand.yawDegrees()));
        }

        EntityInteractPlan missing = planner().planEntityInteract(new EntityRequest(9L, "zombie", 45), ctx);
        assertEquals(InteractionStatus.UNKNOWN, missing.status());
        GoalContext expired = new GoalContext(snapshot, player(0, 0, 0), 0f, 30L, Map.of(5L, obs),
                MinecraftPlayerProfiles.fromState(player(0, 0, 0), MotionParameters.minecraftDefaults()), 4.5, 1.62);
        EntityInteractPlan expiredPlan = planner().planEntityInteract(new EntityRequest(5L, "zombie", 45), expired);
        assertEquals(InteractionStatus.UNKNOWN, expiredPlan.status());

        // wall between the only possible stand ring and the entity blocks line of sight
        EntityObservation boxedObs = new EntityObservation(6L, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(2.5, 0, 2.5), new Vector3(0, 0, 0), 10L, "world-1", "overworld", 20L, 0.05);
        EnvironmentSnapshot walled = new Env().floor()
                .box(1, 0, 2, 2, 4, 3).box(3, 0, 2, 4, 4, 3)
                .box(2, 0, 1, 3, 4, 2).box(2, 0, 3, 3, 4, 4).snapshot();
        GoalContext walledCtx = context(walled, player(0, 0, 0)).withEntities(Map.of(6L, boxedObs));
        EntityInteractPlan blocked = planner().planEntityInteract(new EntityRequest(6L, "zombie", 45), walledCtx);
        assertEquals(InteractionStatus.UNREACHABLE, blocked.status());
    }

    @Test
    void descriptorsVerificationAndRequestsValidateInputs() {
        BlockDescriptor d = new BlockDescriptor("minecraft:oak_stairs", Map.of("facing", "east", "half", "bottom"));
        assertEquals("minecraft:oak_stairs[facing=east,half=bottom]", d.describe());
        assertEquals("minecraft:stone", new BlockDescriptor("minecraft:stone").describe());
        assertThrows(IllegalArgumentException.class, () -> new BlockDescriptor(" "));
        java.util.Map<String, String> nullValue = new java.util.HashMap<>();
        nullValue.put("a", null);
        assertThrows(IllegalArgumentException.class, () -> new BlockDescriptor("x", nullValue));

        assertThrows(IllegalArgumentException.class, () -> Verification.blockChanged(null, "air", 10));
        assertThrows(IllegalArgumentException.class, () -> Verification.blockChanged(new BlockPos(0, 0, 0), "air", 0));
        assertThrows(IllegalArgumentException.class, () -> Verification.screenOpened(new BlockPos(0, 0, 0), "chest", " ", 10));
        assertThrows(IllegalArgumentException.class, () -> Verification.entityInteracted(" ", 10));
        assertThrows(IllegalArgumentException.class, () -> new Verification(null, "", 10, null, "", ""));
        Verification item = Verification.itemDelta(new BlockPos(1, 2, 3), "+1 minecraft:dirt", 20);
        assertEquals(VerifyMethod.ITEM_DELTA, item.verifyMethod());

        assertThrows(IllegalArgumentException.class, () -> new PlaceRequest(new BlockDescriptor("x"),
                0, 0, 0, Direction.UP, 1.5, 0.5, 10));
        assertThrows(IllegalArgumentException.class, () -> new PlaceRequest(new BlockDescriptor("x"),
                0, 0, 0, null, 0.5, 0.5, 10));
        assertThrows(IllegalArgumentException.class, () -> new PlaceRequest(new BlockDescriptor("x"),
                0, 0, 0, Direction.UP, 0.5, 0.5, 0));
        assertThrows(IllegalArgumentException.class, () -> new BreakRequest(0, 0, 0, " ", 10));
        assertThrows(IllegalArgumentException.class, () -> new ContainerRequest(new BlockDescriptor("x"),
                0, 0, 0, " ", 10));
        assertThrows(IllegalArgumentException.class, () -> new EntityRequest(1, " ", 10));
    }
}
