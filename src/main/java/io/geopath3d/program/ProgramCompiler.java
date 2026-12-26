package io.geopath3d.program;

import io.geopath3d.api.Capabilities;
import io.geopath3d.api.MovementMode;
import io.geopath3d.api.goal.GoalType;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Compiles/validates a movement program AST (contract §15): inlines TASK/SUBTASK subroutine
 * references up to {@code maxProgramDepth}, checks capabilities and limits, and computes a
 * bounded executable step count. Execution scheduling (loop counters, pause/resume/cancel/
 * modify) belongs to mc-ai; this compiler never executes anything.
 */
public final class ProgramCompiler {
    public enum Status { OK, INVALID }

    public record CompileResult(Status status, CompiledProgram program, List<String> errors) {
        public CompileResult {
            if (status == null) throw new IllegalArgumentException("status required");
            errors = errors == null ? List.of() : List.copyOf(errors);
        }
        public boolean ok() { return status == Status.OK; }
        public CompiledProgram requireProgram() {
            if (!ok() || program == null) throw new IllegalStateException("program is invalid: " + errors);
            return program;
        }
    }

    public record CompiledProgram(ProgramNode root, Map<String, ProgramNode> subroutines,
                                  int nodeCount, int maxDepth, long stepBound,
                                  Set<MovementMode> requiredModes, Set<GoalType> requiredGoalTypes,
                                  List<String> diagnostics) {
        public CompiledProgram {
            if (root == null) throw new IllegalArgumentException("root required");
            subroutines = subroutines == null ? Map.of() : Map.copyOf(subroutines);
            requiredModes = requiredModes == null ? Set.of() : Set.copyOf(requiredModes);
            requiredGoalTypes = requiredGoalTypes == null ? Set.of() : Set.copyOf(requiredGoalTypes);
            diagnostics = diagnostics == null ? List.of() : List.copyOf(diagnostics);
        }
    }

    private ProgramCompiler() {}

    public static CompileResult compile(ProgramNode root, Map<String, ProgramNode> subroutines,
                                        Capabilities capabilities, Capabilities.Limits limits) {
        if (root == null || capabilities == null || limits == null)
            throw new IllegalArgumentException("root, capabilities and limits required");
        Map<String, ProgramNode> subs = subroutines == null ? Map.of() : Map.copyOf(subroutines);
        Ctx ctx = new Ctx(subs, capabilities, limits);
        Walked walked = ctx.walk(root, 0);
        if (ctx.stepBoundOverflow) {
            ctx.error("program step bound overflow");
        } else if (walked.bound > limits.maxProgramSteps()) {
            ctx.error("program step bound " + walked.bound + " exceeds maxProgramSteps "
                    + limits.maxProgramSteps());
        }
        if (!ctx.errors.isEmpty()) {
            return new CompileResult(Status.INVALID, null, ctx.errors);
        }
        CompiledProgram program = new CompiledProgram(walked.node, subs, ctx.nodeCount, ctx.maxDepth,
                walked.bound, ctx.modes, ctx.goalTypes, List.of());
        return new CompileResult(Status.OK, program, List.of());
    }

    private record Walked(ProgramNode node, long bound) {}

    private static final class Ctx {
        final Map<String, ProgramNode> subroutines;
        final Capabilities capabilities;
        final Capabilities.Limits limits;
        final List<String> errors = new ArrayList<>();
        final EnumSet<MovementMode> modes = EnumSet.noneOf(MovementMode.class);
        final EnumSet<GoalType> goalTypes = EnumSet.noneOf(GoalType.class);
        int nodeCount;
        int maxDepth;
        boolean stepBoundOverflow;

        Ctx(Map<String, ProgramNode> subroutines, Capabilities capabilities, Capabilities.Limits limits) {
            this.subroutines = subroutines;
            this.capabilities = capabilities;
            this.limits = limits;
        }

        void error(String message) {
            if (errors.size() < 32) errors.add(message);
        }

        Walked walk(ProgramNode node, int depth) {
            if (node == null) return new Walked(null, 0);
            nodeCount++;
            if (nodeCount > limits.maxProgramNodes()) {
                if (nodeCount == limits.maxProgramNodes() + 1)
                    error("program node count exceeds maxProgramNodes " + limits.maxProgramNodes());
                return new Walked(node, 0);
            }
            int d = depth + 1;
            maxDepth = Math.max(maxDepth, d);
            if (d > limits.maxProgramDepth()) {
                error("program depth " + d + " exceeds maxProgramDepth " + limits.maxProgramDepth());
                return new Walked(node, 0);
            }
            return switch (node) {
                case ProgramNode.Sequence s -> {
                    List<ProgramNode> out = new ArrayList<>(s.steps().size());
                    long bound = 0;
                    for (ProgramNode child : s.steps()) {
                        Walked w = walk(child, d);
                        out.add(w.node);
                        bound = add(bound, w.bound);
                    }
                    yield new Walked(new ProgramNode.Sequence(out), bound);
                }
                case ProgramNode.Loop l -> {
                    if (l.maxIterations() > limits.maxIterationsPerLoop())
                        error("loop maxIterations " + l.maxIterations() + " exceeds maxIterationsPerLoop "
                                + limits.maxIterationsPerLoop());
                    Walked body = walk(l.body(), d);
                    yield new Walked(new ProgramNode.Loop(l.maxIterations(), l.until(), body.node),
                            mul(l.maxIterations(), body.bound));
                }
                case ProgramNode.NestedLoop nl -> {
                    if (nl.maxOuterIterations() > limits.maxIterationsPerLoop()
                            || nl.maxInnerIterations() > limits.maxIterationsPerLoop())
                        error("nested loop bounds exceed maxIterationsPerLoop " + limits.maxIterationsPerLoop());
                    Walked body = walk(nl.body(), d);
                    long inner = mul(nl.maxInnerIterations(), body.bound);
                    yield new Walked(new ProgramNode.NestedLoop(nl.maxOuterIterations(),
                            nl.maxInnerIterations(), nl.until(), body.node),
                            mul(nl.maxOuterIterations(), inner));
                }
                case ProgramNode.Conditional c -> {
                    Walked thenW = walk(c.thenBranch(), d);
                    Walked elseW = c.elseBranch() == null ? new Walked(null, 0) : walk(c.elseBranch(), d);
                    yield new Walked(new ProgramNode.Conditional(c.condition(), thenW.node, elseW.node),
                            Math.max(thenW.bound, elseW.bound));
                }
                case ProgramNode.Wait w -> {
                    if (w.ticks() > limits.maxWaitTicks())
                        error("wait ticks " + w.ticks() + " exceeds maxWaitTicks " + limits.maxWaitTicks());
                    requireMode(MovementMode.WAIT);
                    yield new Walked(w, 1);
                }
                case ProgramNode.Task t -> inline(t.name(), d);
                case ProgramNode.Subtask t -> inline(t.name(), d);
                case ProgramNode.Retry r -> {
                    if (r.maxAttempts() > limits.maxIterationsPerLoop())
                        error("retry maxAttempts " + r.maxAttempts() + " exceeds maxIterationsPerLoop "
                                + limits.maxIterationsPerLoop());
                    Walked body = walk(r.body(), d);
                    yield new Walked(new ProgramNode.Retry(r.maxAttempts(), body.node),
                            mul(r.maxAttempts(), body.bound));
                }
                case ProgramNode.Fallback f -> {
                    List<ProgramNode> out = new ArrayList<>(f.alternatives().size());
                    long bound = 0;
                    for (ProgramNode alt : f.alternatives()) {
                        Walked w = walk(alt, d);
                        out.add(w.node);
                        bound = add(bound, w.bound);
                    }
                    yield new Walked(new ProgramNode.Fallback(out), bound);
                }
                case ProgramNode.Move m -> {
                    if (!capabilities.supportsMovementMode(m.mode()))
                        error("unsupported movement mode: " + m.mode());
                    if (!capabilities.supportsGoalType(m.goal().type()))
                        error("unsupported goal type: " + m.goal().type());
                    modes.add(m.mode());
                    goalTypes.add(m.goal().type());
                    yield new Walked(m, 1);
                }
                case ProgramNode.Stop s -> {
                    requireMode(MovementMode.STOP);
                    yield new Walked(s, 1);
                }
                case ProgramNode.LookAt l -> {
                    requireMode(MovementMode.LOOK_AT);
                    yield new Walked(l, 1);
                }
            };
        }

        private Walked inline(String name, int depth) {
            ProgramNode body = subroutines.get(name);
            if (body == null) {
                error("unknown subroutine: " + name);
                return new Walked(new ProgramNode.Stop(), 0);
            }
            if (depth >= limits.maxProgramDepth()) {
                error("subroutine '" + name + "' exceeds maxProgramDepth " + limits.maxProgramDepth());
                return new Walked(new ProgramNode.Stop(), 0);
            }
            return walk(body, depth);
        }

        private void requireMode(MovementMode mode) {
            if (!capabilities.supportsMovementMode(mode)) error("unsupported movement mode: " + mode);
            modes.add(mode);
        }

        private long add(long a, long b) {
            if (a == Long.MAX_VALUE || b == Long.MAX_VALUE) { stepBoundOverflow = true; return Long.MAX_VALUE; }
            try {
                return Math.addExact(a, b);
            } catch (ArithmeticException overflow) {
                stepBoundOverflow = true;
                return Long.MAX_VALUE;
            }
        }

        private long mul(long a, long b) {
            if (a == 0 || b == 0) return 0;
            try {
                return Math.multiplyExact(a, b);
            } catch (ArithmeticException overflow) {
                stepBoundOverflow = true;
                return Long.MAX_VALUE;
            }
        }
    }
}
