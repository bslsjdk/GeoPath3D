package io.geopath3d.program;

import io.geopath3d.api.BlockPos;
import io.geopath3d.api.Capabilities;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.MovementMode;
import io.geopath3d.api.goal.Direction;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ProgramCompilerTest {
    private static final Capabilities CAPS = new GeoPath3D().capabilities();
    private static final Capabilities.Limits LIMITS = CAPS.limits();

    private static ProgramNode move(MovementMode mode) {
        return new ProgramNode.Move(mode, new GoalSpec.WorldPosition(new Vector3(1, 0, 1)));
    }

    private static ProgramCompiler.CompileResult compile(ProgramNode root, Map<String, ProgramNode> subs) {
        return ProgramCompiler.compile(root, subs, CAPS, LIMITS);
    }

    @Test
    void compilesValidSequenceWithActionsWaitStopLookAt() {
        ProgramNode root = new ProgramNode.Sequence(List.of(
                move(MovementMode.WALK),
                new ProgramNode.Wait(5),
                new ProgramNode.LookAt(90f, 10f),
                new ProgramNode.Stop()));
        ProgramCompiler.CompileResult res = compile(root, Map.of());
        assertTrue(res.ok(), "errors=" + res.errors());
        ProgramCompiler.CompiledProgram p = res.requireProgram();
        assertEquals(5, p.nodeCount());
        assertEquals(4L, p.stepBound());
        assertEquals(Set.of(MovementMode.WALK, MovementMode.WAIT, MovementMode.LOOK_AT, MovementMode.STOP),
                p.requiredModes());
        assertEquals(Set.of(GoalType.WORLD_POSITION), p.requiredGoalTypes());
        assertEquals(2, p.maxDepth());
        assertInstanceOf(ProgramNode.Sequence.class, p.root());
    }

    @Test
    void refusesUnsupportedMovementModeAndGoalType() {
        ProgramCompiler.CompileResult swim = compile(move(MovementMode.SWIM), Map.of());
        assertFalse(swim.ok());
        assertTrue(swim.errors().stream().anyMatch(e -> e.contains("unsupported movement mode: SWIM")));

        ProgramCompiler.CompileResult climb = compile(move(MovementMode.CLIMB), Map.of());
        assertFalse(climb.ok());
        assertTrue(climb.errors().stream().anyMatch(e -> e.contains("unsupported movement mode: CLIMB")));

        // 0.5.0: SPRINT/SNEAK are declared by default capabilities and compile successfully.
        ProgramCompiler.CompileResult sprint = compile(move(MovementMode.SPRINT), Map.of());
        assertTrue(sprint.ok(), "SPRINT must compile in 0.5.0: " + sprint.errors());
        ProgramCompiler.CompileResult sneak = compile(move(MovementMode.SNEAK), Map.of());
        assertTrue(sneak.ok(), "SNEAK must compile in 0.5.0: " + sneak.errors());

        Capabilities narrow = new Capabilities(CAPS.protocolVersion(), Set.of(GoalType.WORLD_POSITION),
                EnumSet.of(MovementMode.WALK), CAPS.supportedActions(), CAPS.supportedPlanKinds(), LIMITS,
                CAPS.motionModel(), CAPS.dynamicEntityModel(), CAPS.worldStateRequirements());
        ProgramNode root = new ProgramNode.Move(MovementMode.WALK,
                new GoalSpec.BlockCenter(1, 0, 1));
        ProgramCompiler.CompileResult res = ProgramCompiler.compile(root, Map.of(), narrow, LIMITS);
        assertFalse(res.ok());
        assertTrue(res.errors().stream().anyMatch(e -> e.contains("unsupported goal type: BLOCK_CENTER")));
    }

    @Test
    void enforcesWaitIterationRetryAndStepLimits() {
        ProgramCompiler.CompileResult wait = compile(new ProgramNode.Wait(LIMITS.maxWaitTicks() + 1), Map.of());
        assertFalse(wait.ok());
        assertTrue(wait.errors().stream().anyMatch(e -> e.contains("maxWaitTicks")));

        ProgramCompiler.CompileResult loop = compile(
                new ProgramNode.Loop(LIMITS.maxIterationsPerLoop() + 1, null, move(MovementMode.WALK)), Map.of());
        assertFalse(loop.ok());
        assertTrue(loop.errors().stream().anyMatch(e -> e.contains("maxIterationsPerLoop")));

        ProgramCompiler.CompileResult retry = compile(
                new ProgramNode.Retry(LIMITS.maxIterationsPerLoop() + 1, move(MovementMode.WALK)), Map.of());
        assertFalse(retry.ok());
        assertTrue(retry.errors().stream().anyMatch(e -> e.contains("maxIterationsPerLoop")));

        ProgramCompiler.CompileResult huge = compile(new ProgramNode.Loop(LIMITS.maxIterationsPerLoop(), null,
                new ProgramNode.Loop(LIMITS.maxIterationsPerLoop(), null, new ProgramNode.Wait(1))), Map.of());
        assertFalse(huge.ok());
        assertTrue(huge.errors().stream().anyMatch(e -> e.contains("step bound") && e.contains("maxProgramSteps")),
                "errors=" + huge.errors());
    }

    @Test
    void computesBoundedStepCountsForLoopsConditionalsRetryFallback() {
        ProgramCompiler.CompileResult loop = compile(new ProgramNode.Loop(3, null,
                new ProgramNode.Sequence(List.of(move(MovementMode.WALK), new ProgramNode.Wait(2)))), Map.of());
        assertTrue(loop.ok());
        assertEquals(6L, loop.requireProgram().stepBound());
        assertEquals(4, loop.requireProgram().nodeCount());

        ProgramCompiler.CompileResult nested = compile(new ProgramNode.NestedLoop(2, 3,
                new Condition.OnGround(), move(MovementMode.WALK)), Map.of());
        assertTrue(nested.ok());
        assertEquals(6L, nested.requireProgram().stepBound());

        ProgramCompiler.CompileResult cond = compile(new ProgramNode.Conditional(new Condition.OnGround(),
                move(MovementMode.WALK), new ProgramNode.Sequence(List.of(
                new ProgramNode.Wait(1), new ProgramNode.Wait(2), new ProgramNode.Wait(3)))), Map.of());
        assertTrue(cond.ok());
        assertEquals(3L, cond.requireProgram().stepBound());

        ProgramCompiler.CompileResult condNoElse = compile(new ProgramNode.Conditional(new Condition.OnGround(),
                move(MovementMode.WALK), null), Map.of());
        assertTrue(condNoElse.ok());
        assertEquals(1L, condNoElse.requireProgram().stepBound());

        ProgramCompiler.CompileResult retry = compile(new ProgramNode.Retry(3,
                new ProgramNode.Sequence(List.of(move(MovementMode.WALK), move(MovementMode.WALK)))), Map.of());
        assertTrue(retry.ok());
        assertEquals(6L, retry.requireProgram().stepBound());

        ProgramCompiler.CompileResult fallback = compile(new ProgramNode.Fallback(List.of(
                move(MovementMode.WALK), new ProgramNode.Wait(2))), Map.of());
        assertTrue(fallback.ok());
        assertEquals(2L, fallback.requireProgram().stepBound());
    }

    @Test
    void inlinesTaskAndSubtaskWithParameters() {
        Map<String, ProgramNode> subs = Map.of("go", move(MovementMode.WALK));
        ProgramNode root = new ProgramNode.Sequence(List.of(
                new ProgramNode.Task("go", Map.of("target", "a")),
                new ProgramNode.Subtask("go", Map.of())));
        ProgramCompiler.CompileResult res = compile(root, subs);
        assertTrue(res.ok(), "errors=" + res.errors());
        ProgramCompiler.CompiledProgram p = res.requireProgram();
        assertEquals(5, p.nodeCount());
        assertEquals(2L, p.stepBound());
        ProgramNode.Sequence expanded = (ProgramNode.Sequence) p.root();
        assertInstanceOf(ProgramNode.Move.class, expanded.steps().get(0));
        assertInstanceOf(ProgramNode.Move.class, expanded.steps().get(1));

        ProgramCompiler.CompileResult unknown = compile(new ProgramNode.Task("missing", Map.of()), Map.of());
        assertFalse(unknown.ok());
        assertTrue(unknown.errors().stream().anyMatch(e -> e.contains("unknown subroutine: missing")));
    }

    @Test
    void boundsSubroutineRecursionDepth() {
        Map<String, ProgramNode> recursive = Map.of("a", new ProgramNode.Task("a", Map.of()));
        ProgramCompiler.CompileResult res = compile(new ProgramNode.Task("a", Map.of()), recursive);
        assertFalse(res.ok());
        assertTrue(res.errors().stream().anyMatch(e -> e.contains("maxProgramDepth")), "errors=" + res.errors());

        Map<String, ProgramNode> chain = new java.util.LinkedHashMap<>();
        for (int i = 0; i < 5; i++) chain.put("s" + i, new ProgramNode.Task("s" + (i + 1), Map.of()));
        chain.put("s5", move(MovementMode.WALK));
        ProgramCompiler.CompileResult ok = compile(new ProgramNode.Task("s0", Map.of()), chain);
        assertTrue(ok.ok(), "errors=" + ok.errors());

        Map<String, ProgramNode> deep = new java.util.LinkedHashMap<>();
        for (int i = 0; i < 20; i++) deep.put("d" + i, new ProgramNode.Task("d" + (i + 1), Map.of()));
        deep.put("d20", move(MovementMode.WALK));
        ProgramCompiler.CompileResult bad = compile(new ProgramNode.Task("d0", Map.of()), deep);
        assertFalse(bad.ok());
        assertTrue(bad.errors().stream().anyMatch(e -> e.contains("maxProgramDepth")));
    }

    @Test
    void enforcesProgramNodeCountLimit() {
        List<ProgramNode> many = new ArrayList<>();
        for (int i = 0; i < LIMITS.maxProgramNodes() + 10; i++) many.add(new ProgramNode.Wait(1));
        ProgramCompiler.CompileResult res = compile(new ProgramNode.Sequence(many), Map.of());
        assertFalse(res.ok());
        assertTrue(res.errors().stream().anyMatch(e -> e.contains("maxProgramNodes")), "errors=" + res.errors());
    }

    @Test
    void conditionEvaluatorHandlesAllConditionKinds() {
        ProgramState state = new ProgramState(new Vector3(1, 0, 2), new Vector3(0.1, 0, 0), true, 50, 4,
                Map.of(new BlockPos(1, 0, 2), "minecraft:stone"),
                Map.of(7L, new Vector3(2, 0, 2)),
                Map.of("mode", "fast"));
        assertTrue(ConditionEvaluator.evaluate(new Condition.PositionInRegion(AABB.of(0, 0, 0, 2, 0, 3)), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.PositionInRegion(AABB.of(5, 0, 5, 6, 0, 6)), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.DistanceTo(new Vector3(1, 0, 2), 0.01), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.DistanceTo(new Vector3(5, 0, 5), 1.0), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.OnGround(), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.VelocityBelow(0.2), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.VelocityBelow(0.05), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.BlockAt(new BlockPos(1, 0, 2), "minecraft:stone"), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.BlockAt(new BlockPos(0, 0, 0), "minecraft:stone"), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.EntityNear(7L, 1.1), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.EntityNear(8L, 100.0), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.TickAtLeast(50), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.TickAtLeast(51), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.IterationAtLeast(4), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.IterationAtLeast(5), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.VariableEquals("mode", "fast"), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.VariableEquals("mode", "slow"), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.And(List.of(
                new Condition.OnGround(), new Condition.TickAtLeast(10))), state));
        assertFalse(ConditionEvaluator.evaluate(new Condition.And(List.of(
                new Condition.OnGround(), new Condition.TickAtLeast(100))), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.Or(List.of(
                new Condition.TickAtLeast(100), new Condition.OnGround())), state));
        assertTrue(ConditionEvaluator.evaluate(new Condition.Not(new Condition.TickAtLeast(100)), state));
        assertThrows(IllegalArgumentException.class, () -> ConditionEvaluator.evaluate(null, state));
        assertThrows(IllegalArgumentException.class, () -> ConditionEvaluator.evaluate(new Condition.OnGround(), null));

        ProgramState updated = state.withIterationCount(9).withVariables(Map.of("mode", "slow"));
        assertEquals(9, updated.iterationCount());
        assertTrue(ConditionEvaluator.evaluate(new Condition.IterationAtLeast(9), updated));
        assertTrue(ConditionEvaluator.evaluate(new Condition.VariableEquals("mode", "slow"), updated));
    }

    @Test
    void programNodeAndResultValidation() {
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Sequence(List.of()));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Loop(0, null, new ProgramNode.Stop()));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Conditional(null, new ProgramNode.Stop(), null));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Wait(0));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Task(" ", Map.of()));
        java.util.Map<String, String> nullValue = new java.util.HashMap<>();
        nullValue.put("a", null);
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Task("x", nullValue));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Retry(0, new ProgramNode.Stop()));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Fallback(List.of()));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.LookAt(Float.NaN, 0));
        assertThrows(IllegalArgumentException.class, () -> new ProgramNode.Move(null,
                new GoalSpec.WorldPosition(new Vector3(0, 0, 0))));
        ProgramCompiler.CompileResult invalid = compile(new ProgramNode.Wait(LIMITS.maxWaitTicks() + 1), Map.of());
        assertThrows(IllegalStateException.class, invalid::requireProgram);
    }
}
