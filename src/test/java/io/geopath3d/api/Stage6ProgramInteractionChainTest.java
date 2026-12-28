package io.geopath3d.api;

import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.goal.Direction;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.interaction.BlockDescriptor;
import io.geopath3d.interaction.BreakPlan;
import io.geopath3d.interaction.BreakRequest;
import io.geopath3d.interaction.ContainerPlan;
import io.geopath3d.interaction.ContainerRequest;
import io.geopath3d.interaction.EntityInteractPlan;
import io.geopath3d.interaction.EntityRequest;
import io.geopath3d.interaction.InteractionPlanner;
import io.geopath3d.interaction.InteractionStatus;
import io.geopath3d.interaction.PlacePlan;
import io.geopath3d.interaction.PlaceRequest;
import io.geopath3d.interaction.Verification;
import io.geopath3d.interaction.VerifyMethod;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.program.Condition;
import io.geopath3d.program.ConditionEvaluator;
import io.geopath3d.program.ProgramCompiler;
import io.geopath3d.program.ProgramNode;
import io.geopath3d.program.ProgramState;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Stage 6 pure-Java chain: program compile/validate -> condition evaluation -> goal resolution ->
 * interaction plans with structured verification, all against one collected snapshot. Execution
 * and real-game verification remain on the mc-ai side (contract §15/§16).
 */
class Stage6ProgramInteractionChainTest {
    private static final double F = 64.0;
    private static final String WORLD = "world-1";
    private static final String DIM = "overworld";

    private static final class StageWorld implements WorldStateSource {
        long env = 3;

        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }

        @Override public Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && x >= -8 && x <= 8 && z >= -8 && z <= 8)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
            if (y == 64 && x == 3 && z == 0)
                return new BoxShape(AABB.of(3, 64, 0, 4, 65, 1)); // container block
            if (y == 64 && x == 3 && z == 2)
                return new BoxShape(AABB.of(3, 64, 2, 4, 65, 3)); // breakable block
            return null;
        }

        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            return SurfaceProperties.defaultSurface();
        }

        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return 1L; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public Object worldIdentity() { return WORLD; }
        @Override public String worldDimension() { return DIM; }
        @Override public int minY() { return 60; }
        @Override public int maxY() { return 70; }
    }

    private static EnvironmentSnapshot collect() {
        StageWorld source = new StageWorld();
        IncrementalSnapshotCollector collector = new IncrementalSnapshotCollector(source, WORLD, DIM,
                -4, 63, -4, 4, 68, 4, 64);
        int guard = 0;
        while (!collector.isComplete() && guard++ < 1000) collector.collectSlice(64);
        assertTrue(collector.isComplete(), "snapshot collection must complete");
        assertTrue(collector.isConsistent(), "inconsistency=" + collector.inconsistency());
        return collector.build().snapshot();
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static EntityObservation entity(long id, double x, double z) {
        return EntityObservation.unknownMotion(id, "minecraft:zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(x, F, z), Vector3.ZERO, 100L, WORLD, DIM);
    }

    private static GoalContext context(EnvironmentSnapshot snapshot, Map<Long, EntityObservation> entities) {
        PlayerState p = player();
        MovementProfile profile = MinecraftPlayerProfiles.fromState(p, MotionParameters.minecraftDefaults());
        return new GoalContext(snapshot, p, 0f, 100L, entities, profile, 4.5, 1.62);
    }

    @Test
    void programCompilesEvaluatesConditionsAndResolvesGoalsOnCollectedSnapshot() {
        EnvironmentSnapshot snapshot = collect();
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GoalSpec moveGoal = new GoalSpec.WorldPosition(new Vector3(1.5, F, 0.5));
        GoalSpec containerGoal = new GoalSpec.BlockCenter(3, 64, 0);

        Map<String, ProgramNode> subs = Map.of(
                "patrol", new ProgramNode.Sequence(List.of(
                        new ProgramNode.Move(MovementMode.WALK, moveGoal),
                        new ProgramNode.Wait(2))),
                "look", new ProgramNode.LookAt(90f, 0f));

        ProgramNode root = new ProgramNode.Sequence(List.of(
                new ProgramNode.Move(MovementMode.WALK, moveGoal),
                new ProgramNode.LookAt(90f, 0f),
                new ProgramNode.Wait(5),
                new ProgramNode.Conditional(
                        new Condition.BlockAt(new BlockPos(3, 64, 2), "minecraft:stone"),
                        new ProgramNode.Wait(2), new ProgramNode.Stop()),
                new ProgramNode.Loop(3, new Condition.IterationAtLeast(2),
                        new ProgramNode.Sequence(List.of(new ProgramNode.Wait(1)))),
                new ProgramNode.NestedLoop(2, 2, new Condition.TickAtLeast(10),
                        new ProgramNode.Sequence(List.of(new ProgramNode.Wait(1)))),
                new ProgramNode.Retry(2, new ProgramNode.Move(MovementMode.WALK, moveGoal)),
                new ProgramNode.Fallback(List.of(
                        new ProgramNode.Move(MovementMode.WALK, moveGoal), new ProgramNode.Stop())),
                new ProgramNode.Task("patrol", Map.of()),
                new ProgramNode.Subtask("look", Map.of())));

        ProgramCompiler.CompileResult compiled = ProgramCompiler.compile(root, subs,
                api.capabilities(), api.capabilities().limits());
        assertTrue(compiled.ok(), "errors=" + compiled.errors());
        ProgramCompiler.CompiledProgram program = compiled.requireProgram();
        assertTrue(program.stepBound() > 0);
        assertTrue(program.nodeCount() > 0);
        assertTrue(program.requiredModes().contains(MovementMode.WALK));
        assertTrue(program.requiredGoalTypes().contains(GoalType.WORLD_POSITION));

        // goal resolution for program Move goals against the same snapshot
        GoalContext ctx = context(snapshot, Map.of());
        GoalResolution r1 = api.resolveGoal(moveGoal, ctx);
        assertEquals(GoalResolution.Status.RESOLVED, r1.status());
        assertEquals(new Vector3(1.5, F, 0.5), r1.best().feetPosition());
        GoalResolution r2 = api.resolveGoal(containerGoal, ctx);
        assertEquals(GoalResolution.Status.RESOLVED, r2.status(),
                "block-center goal on top of a solid block must be resolvable");

        // pure condition evaluation with a caller-supplied ProgramState
        ProgramState state = ProgramState.of(new Vector3(1.5, F, 0.5), true, 120L)
                .withIterationCount(2)
                .withBlocks(Map.of(new BlockPos(3, 64, 2), "minecraft:stone"))
                .withEntities(Map.of(7L, new Vector3(2.5, F, 0.5)))
                .withVariables(Map.of("phase", "patrol"));
        assertTrue(ConditionEvaluator.evaluate(new Condition.PositionInRegion(
                AABB.of(1, F, 0, 2, F + 1, 1)), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.OnGround(), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.BlockAt(new BlockPos(3, 64, 2), "minecraft:stone"), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.BlockAt(new BlockPos(3, 64, 2), "minecraft:air"), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.TickAtLeast(100), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.IterationAtLeast(2), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.VariableEquals("phase", "patrol"), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.EntityNear(7L, 2.0), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.DistanceTo(new Vector3(2.5, F, 0.5), 2.0), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.VelocityBelow(0.1), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.And(List.of(
                new Condition.OnGround(), new Condition.TickAtLeast(100))), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.Or(List.of(
                new Condition.TickAtLeast(9999), new Condition.OnGround())), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.Not(new Condition.TickAtLeast(9999)), state));
    }

    @Test
    void programCompilerRejectsUnsupportedModesUnknownSubroutinesAndRecursion() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GoalSpec moveGoal = new GoalSpec.WorldPosition(new Vector3(1.5, F, 0.5));

        ProgramCompiler.CompileResult sprint = ProgramCompiler.compile(
                new ProgramNode.Move(MovementMode.SPRINT, moveGoal), Map.of(),
                api.capabilities(), api.capabilities().limits());
        assertTrue(sprint.ok(), "0.5.0 declares SPRINT: " + sprint.errors());
        ProgramCompiler.CompileResult sneak = ProgramCompiler.compile(
                new ProgramNode.Move(MovementMode.SNEAK, moveGoal), Map.of(),
                api.capabilities(), api.capabilities().limits());
        assertTrue(sneak.ok(), "0.5.0 declares SNEAK: " + sneak.errors());
        ProgramCompiler.CompileResult swim = ProgramCompiler.compile(
                new ProgramNode.Move(MovementMode.SWIM, moveGoal), Map.of(),
                api.capabilities(), api.capabilities().limits());
        assertFalse(swim.ok(), "SWIM is unsupported and must be rejected");
        assertTrue(swim.errors().stream().anyMatch(e -> e.contains("SWIM")), swim.errors().toString());

        ProgramCompiler.CompileResult unknown = ProgramCompiler.compile(
                new ProgramNode.Task("missing", Map.of()), Map.of(),
                api.capabilities(), api.capabilities().limits());
        assertFalse(unknown.ok());
        assertTrue(unknown.errors().stream().anyMatch(e -> e.contains("missing")), unknown.errors().toString());

        // recursive subroutine reference exceeds the depth limit
        Map<String, ProgramNode> recursive = Map.of(
                "a", new ProgramNode.Subtask("b", Map.of()),
                "b", new ProgramNode.Subtask("a", Map.of()));
        ProgramCompiler.CompileResult recursion = ProgramCompiler.compile(
                new ProgramNode.Task("a", Map.of()), recursive,
                api.capabilities(), api.capabilities().limits());
        assertFalse(recursion.ok(), "recursive subroutines must be rejected");
    }

    @Test
    void interactionPlansCarryStandsAndStructuredVerification() {
        EnvironmentSnapshot snapshot = collect();
        Map<Long, EntityObservation> entities = Map.of(7L, entity(7L, 2.5, 0.5));
        GoalContext ctx = context(snapshot, entities);
        InteractionPlanner planner = new InteractionPlanner(ContactPolicy.ALLOW_TOUCHING);

        // place on top of the container block -> target cell (3,65,0)
        PlacePlan place = planner.planPlace(new PlaceRequest(
                new BlockDescriptor("minecraft:stone"), 3, 64, 0, Direction.UP, 0.5, 0.5, 40), ctx);
        assertEquals(InteractionStatus.OK, place.status(), "diagnostics=" + place.diagnostics());
        assertTrue(place.executable());
        assertFalse(place.stands().isEmpty());
        Verification pv = place.verification();
        assertEquals(VerifyMethod.BLOCK_CHANGED, pv.verifyMethod());
        assertEquals(new BlockPos(3, 65, 0), pv.blockPos());
        assertEquals("minecraft:stone", pv.expectedState());
        assertEquals(40, pv.timeoutTicks());

        // break the stone block at (3,64,2)
        BreakPlan breakPlan = planner.planBreak(new BreakRequest(3, 64, 2, "minecraft:air", 40), ctx);
        assertEquals(InteractionStatus.OK, breakPlan.status(), "diagnostics=" + breakPlan.diagnostics());
        assertEquals(VerifyMethod.BLOCK_CHANGED, breakPlan.verification().verifyMethod());
        assertEquals(new BlockPos(3, 64, 2), breakPlan.verification().blockPos());
        assertEquals("minecraft:air", breakPlan.verification().expectedState());

        // open the container at (3,64,0)
        ContainerPlan container = planner.planContainer(new ContainerRequest(
                new BlockDescriptor("minecraft:chest"), 3, 64, 0, "minecraft:generic_9x3", 40), ctx);
        assertEquals(InteractionStatus.OK, container.status(), "diagnostics=" + container.diagnostics());
        assertEquals(VerifyMethod.SCREEN_OPENED, container.verification().verifyMethod());
        assertEquals("minecraft:generic_9x3", container.verification().expectedScreen());
        assertEquals(new BlockPos(3, 64, 0), container.verification().blockPos());

        // interact with the observed entity
        EntityInteractPlan entityPlan = planner.planEntityInteract(new EntityRequest(7L, "interacted", 40), ctx);
        assertEquals(InteractionStatus.OK, entityPlan.status(), "diagnostics=" + entityPlan.diagnostics());
        assertTrue(entityPlan.executable());
        assertFalse(entityPlan.stands().isEmpty());
        assertNotNull(entityPlan.verification());
        assertEquals(VerifyMethod.ENTITY_INTERACTED, entityPlan.verification().verifyMethod());
        assertEquals("interacted", entityPlan.verification().expectedState());

        // every stand is finite and within reach
        for (var stand : place.stands()) {
            assertTrue(Double.isFinite(stand.eyeDistance()) && stand.eyeDistance() <= 4.5 + 1e-9);
            assertTrue(Float.isFinite(stand.yawDegrees()) && Float.isFinite(stand.pitchDegrees()));
        }
        // the chosen interaction stand is a navigable goal: the execution orchestrator walks
        // there with GoalSpec.WorldPosition before aiming and operating
        var chosen = place.stands().get(0);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        GoalResolution nav = api.resolveGoal(new GoalSpec.WorldPosition(chosen.feetPosition()), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, nav.status(),
                "interaction stand must be resolvable as a navigation goal: " + nav.diagnostics());
        assertEquals(chosen.feetPosition(), nav.best().feetPosition());
    }
}
