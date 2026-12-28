package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.collision.DynamicSweepResult;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.PathValidator;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

/**
 * PHASE-30: compact time-expanded action planner (optimized variant of
 * {@link TemporalActionPlanner}, which remains the reference implementation).
 *
 * The only semantic difference is the STATE IDENTITY: a state is keyed by the quantized
 * rest position (1e-9 grid) plus arrival tick instead of exact double coordinates. Audit on
 * the Phase-25 3997-state scenario showed 1073 distinct exact positions collapse to 189 real
 * positions, with a maximum spread inside each group of 2.44e-15 (double round-off only);
 * 806 same-position+same-tick duplicate groups had identical g. Every collision check, action
 * generation, dynamic validation and path reconstruction still uses the REAL physical
 * coordinates stored in the node — only the dedup key is normalized.
 *
 * PHASE-25 reference: time-expanded action planner.
 *
 * State = (action-macro rest position, absolute arrival tick). Every edge is a REAL action
 * macro (rest-to-rest) whose duration in ticks becomes the time increment:
 *     t_next = t_current + duration(action).
 * Each edge must satisfy, in order:
 *   1. static action generation + validation (ActionMotionChecker);
 *   2. ground support at the destination;
 *   3. the WHOLE action time range inside every candidate obstacle's prediction window;
 *   4. dynamic CCD per adjacent trajectory sample interval (TemporalActionValidator semantics);
 *   5. macro rest contract at the endpoint (Action generator guarantees; re-checked).
 *
 * WAIT: a zero-displacement time edge available only when the player is at a real rest state
 * (on ground, no dynamic overlap for the whole wait, support holds). Cost = wait ticks.
 *
 * Algorithm: A* with h = ceil(|p - goal| / maxDisplacementPerTick) (admissible: no action
 * moves more than maxPerTick blocks per tick, dynamic obstacles only add cost, time state
 * never over-estimates). Dijkstra mode (h=0) is provided as the optimality oracle.
 */
public final class CompactTemporalActionPlanner {
    public enum Mode { ASTAR, DIJKSTRA }

    public record Config(Mode mode, int maxExpansions, int maxWaitTicks, int waitGranularity,
                         double maxDisplacementPerTick, boolean allowWait) {}

    public record Stats(int expanded, int generated, int waitTransitions, int dynamicChecks,
                        int unsupportedEdges, int openPeak, int positionStates, int timeStates,
                        long actionGenerationNanos, long dynamicValidationNanos,
                        long waitValidationNanos, long searchOverheadNanos, long revalidationNanos) {
        /** Compatibility constructor for callers/tests that only track counters. */
        public Stats(int expanded, int generated, int waitTransitions, int dynamicChecks,
                     int unsupportedEdges, int openPeak, int positionStates, int timeStates) {
            this(expanded, generated, waitTransitions, dynamicChecks, unsupportedEdges, openPeak,
                    positionStates, timeStates, 0, 0, 0, 0, 0);
        }
    }

    public record Result(Path path, long arrivalTick, boolean success, String reason, Stats stats,
                         TimedPath timedPath) {
        /** Compatibility constructor (no timed schedule). */
        public Result(Path path, long arrivalTick, boolean success, String reason, Stats stats) {
            this(path, arrivalTick, success, reason, stats, null);
        }
    }

    /**
     * PHASE-30: state-space diagnostics (audit only; never changes search decisions).
     * Counters distinguish genuinely different navigation states from duplicates that only
     * differ by floating-point noise in action endpoints.
     */
    public record Diagnostics(
            int expandedStates, int generatedStates, int uniquePositionStates,
            int duplicateStates, int reopenedStates, int queuePushes, int queuePops,
            int stalePops, int dominatedStates,
            int quantizedPositions1e3, int duplicateStates1e3,
            int quantizedPositions1e2, int duplicateStates1e2,
            int exactPositionStates, int distinctTicks,
            double meanEndDeviation, double maxEndDeviation, int bestSize) {
        public String toJson() {
            return "{\"expandedStates\":" + expandedStates
                    + ",\"generatedStates\":" + generatedStates
                    + ",\"uniquePositionStates\":" + uniquePositionStates
                    + ",\"duplicateStates\":" + duplicateStates
                    + ",\"reopenedStates\":" + reopenedStates
                    + ",\"queuePushes\":" + queuePushes
                    + ",\"queuePops\":" + queuePops
                    + ",\"stalePops\":" + stalePops
                    + ",\"dominatedStates\":" + dominatedStates
                    + ",\"quantizedPositions1e3\":" + quantizedPositions1e3
                    + ",\"duplicateStates1e3\":" + duplicateStates1e3
                    + ",\"quantizedPositions1e2\":" + quantizedPositions1e2
                    + ",\"duplicateStates1e2\":" + duplicateStates1e2
                    + ",\"exactPositionStates\":" + exactPositionStates
                    + ",\"distinctTicks\":" + distinctTicks
                    + ",\"meanEndDeviation\":" + meanEndDeviation
                    + ",\"maxEndDeviation\":" + maxEndDeviation
                    + ",\"bestSize\":" + bestSize + "}";
        }
    }

    private static final java.util.concurrent.atomic.AtomicLong PLAN_CALLS = new java.util.concurrent.atomic.AtomicLong();
    /** PHASE-32: number of plan() calls handled by the compact planner (runtime wiring check). */
    public static long planCalls() { return PLAN_CALLS.get(); }
    public static void resetPlanCalls() { PLAN_CALLS.set(0); }

    private volatile Diagnostics lastDiagnostics = new Diagnostics(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);

    /** PHASE-30: diagnostics of the most recent plan() call. */
    public Diagnostics diagnostics() { return lastDiagnostics; }

    /** PHASE-30 audit helper: state snapshot (position, tick, g) of the most recent plan. */
    public record StateEntry(Vector3 pos, long tick, double g) {}
    private volatile List<StateEntry> lastStates = List.of();
    public List<StateEntry> lastStates() { return lastStates; }

    /** Quantization scale for the normalized state identity (1e-9 grid). */
    private static final double QSCALE = 1e9;
    private static long q(double v) { return Math.round(v * QSCALE); }

    private static final class Key {
        final long qx, qy, qz, tick;
        Key(long x, long y, long z, long t) { qx = x; qy = y; qz = z; tick = t; }
        @Override public boolean equals(Object o) {
            return o instanceof Key k && k.tick == tick && k.qx == qx && k.qy == qy && k.qz == qz;
        }
        @Override public int hashCode() {
            long h = qx * 0x9E3779B97F4A7C15L;
            h = (h ^ qy) * 0xBF58476D1CE4E5B9L;
            h = (h ^ qz) * 0x94D049BB133111EBL;
            return Long.hashCode(h ^ tick) * 31 + Long.hashCode(tick);
        }
    }

    private static final class Node {
        final Key key; final double g; final long tick; final double f;
        final Vector3 pos; final Node parent; final Action via; final int waitTicks;
        Node(Key k, double g, long tick, double f, Vector3 pos, Node parent, Action via, int waitTicks) {
            this.key = k; this.g = g; this.tick = tick; this.f = f;
            this.pos = pos; this.parent = parent; this.via = via; this.waitTicks = waitTicks;
        }
    }

    private final ActionMotionChecker checker;
    private final MovementProfile profile;
    private final CollisionWorld world;
    private final Config cfg;
    private final DynamicCollisionDetector detector = new DynamicCollisionDetector();
    /**
     * PHASE-38 step 3b: WAIT support caches. The valid duration per position is determined by
     * one cheap simulation; the WAIT action objects are materialised only for wait edges that
     * actually enter the open set (the old per-position Action[] of all prefixes allocated
     * O(maxWaitTicks^2) samples for every rest position, most of them never used).
     */
    private final java.util.Map<Key, Integer> waitValidCache = new java.util.HashMap<>();
    private final java.util.Map<Key, Action> waitActionCache = new java.util.HashMap<>();
    private final java.util.Map<Key, Boolean> waitStartOkCache = new java.util.HashMap<>();
    private final java.util.List<DynamicObstacle> relevantScratch = new ArrayList<>();
    private final double[] obBoundsScratch = new double[6];
    private SupportModel support;
    private String lastDynReason;

    public CompactTemporalActionPlanner(ActionMotionChecker checker, MovementProfile profile,
                                 EnvironmentSnapshot env, Config cfg) {
        this.checker = checker;
        this.profile = profile;
        this.world = new CollisionWorld(env);
        this.cfg = cfg;
    }

    public Result plan(Vector3 start, Vector3 goal, long startTick,
                       List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        return plan(start, goal, startTick, obstacles, predictionWindowEnd, null);
    }

    /**
     * PHASE-35: cancellable variant. The search checks {@code cancelled} every 16 expansions
     * and returns a failed Result with reason "cancelled" (never a partial path). Used by the
     * runtime so a superseded request stops occupying the single-threaded planner executor.
     * When {@code cancelled} is null the behaviour is identical to the plain overload.
     */
    public Result plan(Vector3 start, Vector3 goal, long startTick,
                       List<DynamicObstacle> obstacles, long predictionWindowEnd,
                       java.util.function.BooleanSupplier cancelled) {
        PLAN_CALLS.incrementAndGet();
        audit.reset();
        waitValidCache.clear();
        waitActionCache.clear();
        waitStartOkCache.clear();
        try {
            return planInternal(start, goal, startTick, obstacles, predictionWindowEnd, cancelled);
        } finally {
            lastDiagnostics = audit.finish();
            if (audit.best != null) {
                List<StateEntry> snapshot = new ArrayList<>(audit.best.size());
                for (Map.Entry<Key, Double> e : audit.best.entrySet())
                    snapshot.add(new StateEntry(new Vector3(e.getKey().qx / QSCALE, e.getKey().qy / QSCALE,
                            e.getKey().qz / QSCALE), e.getKey().tick, e.getValue()));
                lastStates = snapshot;
            } else lastStates = List.of();
        }
    }

    private Result planInternal(Vector3 start, Vector3 goal, long startTick,
                                List<DynamicObstacle> obstacles, long predictionWindowEnd,
                                java.util.function.BooleanSupplier cancelled) {
        if (start == null || goal == null || obstacles == null) {
            return new Result(null, -1, false, "arguments required", new Stats(0, 0, 0, 0, 0, 0, 0, 0));
        }
        long searchStart = System.nanoTime();
        // PHASE-42: when every obstacle provably stays time-invariant over the search window,
        // waiting cannot change any obstacle state (it only delays arrival and shrinks the
        // remaining validity window), so WAIT transitions are skipped as for the empty case.
        boolean timeInvariantObstacles = !obstacles.isEmpty();
        if (timeInvariantObstacles) {
            for (DynamicObstacle ob : obstacles) {
                if (!ob.isTimeInvariant(startTick, predictionWindowEnd)) {
                    timeInvariantObstacles = false;
                    break;
                }
            }
        }
        support = new SupportModel(world, world.defaultPolicy());
        // PHASE-26: a macro rest start requires real ground support; an unsupported start must
        // never become a WAIT source or a goal-equal shortcut.
        if (profile.requiresGroundSupport() && !support.isSupported(profile, start)) {
            return new Result(null, -1, false, "start position lacks ground support",
                    new Stats(0, 0, 0, 0, 0, 0, 0, 0));
        }
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingDouble(n -> n.f));
        Map<Key, Double> best = new HashMap<>();
        Key startKey = new Key(q(start.x()), q(start.y()), q(start.z()), startTick);
        Node startNode = new Node(startKey,
                0, startTick, heuristic(start, goal), start, null, null, 0);
        open.add(startNode);
        best.put(startNode.key, 0.0);
        // PHASE-35: one exact representative position per quantized position cell. Every action
        // is generated/verified at the representative, so the checker cache is keyed by the
        // quantized state identity instead of by double round-off noise (the planner already
        // treats positions within 1e-9 as the same state). Node positions stay exact and all
        // collision/verification work still uses real physical coordinates.
        Map<Key, Vector3> canonicalPos = new HashMap<>();
        canonicalPos.put(new Key(startKey.qx, startKey.qy, startKey.qz, 0), start);

        int expanded = 0, generated = 0, waitTransitions = 0, dynamicChecks = 0, unsupported = 0, openPeak = 0;
        int edgeRejected = 0, horizonRejected = 0, supportRejected = 0;
        String firstEdgeReject = null;
        audit.best = best;
        long tGen = 0, tDyn = 0, tWait = 0;
        Node goalNode = null;
        Map<Vector3, Boolean> supportCache = new HashMap<>();

        while (!open.isEmpty() && expanded < cfg.maxExpansions()) {
            if (cancelled != null && (expanded & 15) == 0 && cancelled.getAsBoolean()) {
                return new Result(null, -1, false, "cancelled",
                        new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                                best.size(), (int) best.keySet().stream().map(k -> k.tick).distinct().count(),
                                tGen, tDyn, tWait, 0, 0));
            }
            openPeak = Math.max(openPeak, open.size());
            Node cur = open.poll();
            audit.pops++;
            if (cur.g > best.getOrDefault(cur.key, Double.POSITIVE_INFINITY) + 1e-12) { audit.stalePops++; continue; }
            expanded++;
            audit.expanded = expanded;
            if (cur.pos.distance(goal) <= 0.35 && Math.abs(cur.pos.y() - goal.y()) <= 0.35) {
                goalNode = cur;
                break; // optimal stop: h admissible (see class doc)
            }
            // --- expansion 1: action edges (8-neighbour grid + step up/down like phase22 planner) ---
            for (double dx = -1; dx <= 1; dx++) {
                for (double dz = -1; dz <= 1; dz++) {
                    if (dx == 0 && dz == 0) continue;
                    for (double dy : new double[]{0, 1, -1}) {
                        Vector3 target = PlanningLattice.neighbor(start, cur.pos, dx, dy, dz);
                        long tg0 = System.nanoTime();
                        MoveCheck mc = checker.check(cur.pos, target);
                        audit.generated++;
                        tGen += System.nanoTime() - tg0;
                        generated++;
                        if (!mc.allowed() || mc.action() == null) {
                            if (!mc.allowed()) {
                                unsupported++;
                                edgeRejected++;
                                if (firstEdgeReject == null) firstEdgeReject = mc.reason();
                            }
                            continue;
                        }
                        Action action = mc.action();
                        // The state lives on the anchored lattice cell, not on the (slightly
                        // overshooting) action endpoint: the endpoint error is bounded by the
                        // action tolerance and must not accumulate along the path.
                        Vector3 canonical = target;
                        double dev = action.end().distance(target);
                        audit.devSum += dev; audit.devCount++; if (dev > audit.devMax) audit.devMax = dev;
                        int duration = action.ticks();
                        long tArrive = cur.tick + duration;
                        if (tArrive > predictionWindowEnd) { unsupported++; horizonRejected++; continue; }
                        // support at endpoint
                        boolean sup = supportCache.computeIfAbsent(canonical,
                                p -> support.isSupported(profile, p));
                        if (!sup) { supportRejected++; continue; }
                        // dynamic CCD over the whole action trajectory on the absolute time axis
                        long td0 = System.nanoTime();
                        var dyn = validateDynamic(action, cur.tick, obstacles, predictionWindowEnd);
                        tDyn += System.nanoTime() - td0;
                        dynamicChecks++;
                        if (dyn != null) { unsupported++; if (lastDynReason == null) lastDynReason = dyn + " tick=" + cur.tick + " action=" + action.kind(); continue; }
                        double ng = cur.g + duration;
                        Key nk = new Key(q(action.end().x()), q(action.end().y()), q(action.end().z()), tArrive);
                        Double old = best.get(nk);
                        if (old == null || ng < old - 1e-12) {
                            if (old != null) audit.reopened++;
                            best.put(nk, ng);
                            if (System.getProperty("phase25.debug") != null) System.out.println("[p25dbg] ACCEPT edge parentTick=" + cur.tick + " to=" + canonical + " arrive=" + tArrive);
                            open.add(new Node(nk, ng, tArrive, ng + heuristic(canonical, goal), canonical, cur, action, 0));
                            audit.pushes++;
                        } else audit.dominated++;
                    }
                }
            }
            // --- expansion 1b: direct action to the exact goal when it is close ---
            // The lattice is anchored at the start, so a goal that is not within the arrival
            // radius of a lattice point (e.g. the player stopped off-grid) could never satisfy
            // the goal test. A direct action from a nearby lattice state reaches the exact goal.
            {
                double gdx = goal.x() - cur.pos.x(), gdz = goal.z() - cur.pos.z();
                double nlx = start.x() + Math.rint(goal.x() - start.x());
                double nly = start.y() + Math.rint(goal.y() - start.y());
                double nlz = start.z() + Math.rint(goal.z() - start.z());
                boolean goalOnLattice = new Vector3(nlx, nly, nlz).distance(goal) <= 0.35;
                if (!goalOnLattice && Math.hypot(gdx, gdz) <= 1.5 && Math.abs(goal.y() - cur.pos.y()) <= 1.5) {
                    MoveCheck mc = checker.check(cur.pos, goal);
                    generated++;
                    if (mc.allowed() && mc.action() != null) {
                        Action action = mc.action();
                        int duration = action.ticks();
                        long tArrive = cur.tick + duration;
                        if (tArrive <= predictionWindowEnd) {
                            var dyn = validateDynamic(action, cur.tick, obstacles, predictionWindowEnd);
                            dynamicChecks++;
                            if (dyn == null) {
                                double ng = cur.g + duration;
                                Key nk = new Key(q(goal.x()), q(goal.y()), q(goal.z()), tArrive);
                                Double old = best.get(nk);
                                if (old == null || ng < old - 1e-12) {
                                    best.put(nk, ng);
                                    canonicalPos.put(new Key(q(goal.x()), q(goal.y()), q(goal.z()), 0), goal);
                                    open.add(new Node(nk, ng, tArrive, ng + heuristic(goal, goal), goal, cur, action, 0));
                                    audit.pushes++;
                                }
                            }
                        }
                    }
                }
            }
            // --- expansion 2: WAIT edge (only from real supported rest; bounded; granular) ---
            if (cfg.allowWait()) {
                boolean rest = supportCache.computeIfAbsent(cur.pos, p -> support.isSupported(profile, p));
                // Waiting can only help against a moving obstacle. With no obstacles the
                // time-expanded graph collapses to a static shortest path; generating WAIT
                // transitions there only multiplies (position, tick) states and exhausts the
                // expansion budget on medium-length flat paths.
                if (rest && cfg.maxWaitTicks() > 0 && !obstacles.isEmpty() && !timeInvariantObstacles) {
                    Key posKey = new Key(cur.key.qx, cur.key.qy, cur.key.qz, 0L);
                    Boolean startOk = waitStartOkCache.get(posKey);
                    if (startOk == null) {
                        var r0 = world.testCollision(profile.collisionShape(), Transform3D.translation(cur.pos));
                        startOk = r0.supported() && !world.defaultPolicy().isCollision(r0.state());
                        waitStartOkCache.put(posKey, startOk);
                    }
                    int validWait = -1;
                    int wait = cfg.waitGranularity();
                    while (wait <= cfg.maxWaitTicks()) {
                        long tAfter = cur.tick + wait;
                        if (tAfter > predictionWindowEnd) break;
                        if (!startOk) {
                            // the old waitSafe returned "start blocked" for the first wait
                            dynamicChecks++;
                            break;
                        }
                        long tw0 = System.nanoTime();
                        var wres = waitSafeObstacles(cur.pos, cur.tick, wait, obstacles, predictionWindowEnd);
                        tWait += System.nanoTime() - tw0;
                        dynamicChecks++;
                        if (wres != null) {
                            // wait safety is monotone in wait length: the whole interval is
                            // checked, so every longer wait includes the same unsafe tick.
                            break;
                        }
                        // PHASE-27: a proven WAIT is a REAL executable action (grounded rest
                        // macro, zero displacement, zero control), never an invisible time jump.
                        if (validWait < 0) {
                            validWait = waitValidCache.computeIfAbsent(posKey,
                                    k -> io.geopath3d.action.WaitAction.validTicks(
                                            profile, world, cur.pos, cfg.maxWaitTicks()));
                        }
                        if (wait <= validWait) {
                            waitTransitions++;
                            double ng = cur.g + wait;
                            Key nk = new Key(cur.key.qx, cur.key.qy, cur.key.qz, tAfter);
                            Double old = best.get(nk);
                            audit.generated++;
                            if (old == null || ng < old - 1e-12) {
                                if (old != null) audit.reopened++;
                                Key wKey = new Key(cur.key.qx, cur.key.qy, cur.key.qz, wait);
                                Action waitAction = waitActionCache.get(wKey);
                                if (waitAction == null) {
                                    waitAction = io.geopath3d.action.WaitAction.buildPrefix(
                                            profile, world, cur.pos, wait);
                                    if (waitAction != null) waitActionCache.put(wKey, waitAction);
                                }
                                if (waitAction != null) {
                                    best.put(nk, ng);
                                    open.add(new Node(nk, ng, tAfter, ng + heuristic(cur.pos, goal), cur.pos, cur, waitAction, wait));
                                    audit.pushes++;
                                }
                            } else audit.dominated++;
                        }
                        wait += cfg.waitGranularity();
                    }
                }
            }
        }
        if (goalNode == null) {
            return new Result(null, -1, false, "no time-expanded path within budget (unsupported=" + unsupported
                    + " edgeRejected=" + edgeRejected + " horizonRejected=" + horizonRejected
                    + " supportRejected=" + supportRejected
                    + " dynamicChecks=" + dynamicChecks + " expanded=" + expanded + " states=" + best.size()
                    + " firstEdgeReject=" + firstEdgeReject
                    + " firstReason=" + lastDynReason + ")",
                    new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                            best.keySet().size(), (int) best.keySet().stream().map(k -> k.tick).distinct().count(),
                            tGen, tDyn, tWait, 0, 0));
        }
        // reconstruct (PHASE-27: WAIT nodes carry a real WAIT action, so every proven time
        // edge — move or wait — becomes an executable path segment)
        List<PathSegment> segs = new ArrayList<>();
        List<Vector3> pts = new ArrayList<>();
        Node n = goalNode;
        while (n.parent != null) {
            if (n.via != null) {
                segs.add(0, PathSegment.ofAction(n.via));
                pts.add(0, n.via.end());
            }
            n = n.parent;
        }
        pts.add(0, start);
        if (segs.isEmpty()) {
            // zero-length schedule (goal at start)
            Path rest = Path.of(List.of(start), profile, world.snapshot().revision());
            var vr0 = new PathValidator(world).validate(rest);
            if (!vr0.valid())
                return new Result(null, -1, false, "start failed static validation",
                        new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                                best.keySet().size(), 1, tGen, tDyn, tWait, 0, 0));
            return new Result(rest.withValidation(vr0), goalNode.tick, true, null,
                    new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                            best.keySet().size(), 1, tGen, tDyn, tWait, 0, 0),
                    null);
        }
        Path p = Path.ofWithSegments(pts, segs, profile, world.snapshot().revision());
        long tr0 = System.nanoTime();
        var vr = new PathValidator(world).validate(p);
        long tRev = System.nanoTime() - tr0;
        if (!vr.valid()) {
            return new Result(null, -1, false, "reconstructed path failed static validation",
                    new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                            best.keySet().size(), (int) best.keySet().stream().map(k -> k.tick).distinct().count(),
                            tGen, tDyn, tWait, 0, 0));
        }
        long totalSearch = System.nanoTime() - searchStart;
        long overhead = Math.max(0, totalSearch - tGen - tDyn - tWait - tRev);
        Path validated = p.withValidation(vr);
        TimedPath timed = TimedPath.of(validated, startTick, goalNode.tick, DynamicRevision.current());
        return new Result(validated, goalNode.tick, true, null,
                new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                        best.keySet().size(), (int) best.keySet().stream().map(k -> k.tick).distinct().count(),
                        tGen, tDyn, tWait, overhead, tRev), timed);
    }

    /**
     * Returns null when the WHOLE wait is proven safe against the dynamic obstacles, else a
     * reason string. Ground support and the static start-blocked check are done once per
     * position by the caller (PHASE-38 step 3b); the obstacle math is unchanged.
     */
    private String waitSafeObstacles(Vector3 pos, long fromTick, int waitTicks,
                                     List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        var body = profile.collisionShape();
        double bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ;
        if (body instanceof io.geopath3d.geometry.BoxShape bs) {
            var lb = bs.box();
            bMinX = lb.minX() + pos.x(); bMinY = lb.minY() + pos.y(); bMinZ = lb.minZ() + pos.z();
            bMaxX = lb.maxX() + pos.x(); bMaxY = lb.maxY() + pos.y(); bMaxZ = lb.maxZ() + pos.z();
        } else {
            var wb = body.worldBounds(Transform3D.translation(pos));
            bMinX = wb.minX(); bMinY = wb.minY(); bMinZ = wb.minZ();
            bMaxX = wb.maxX(); bMaxY = wb.maxY(); bMaxZ = wb.maxZ();
        }
        for (DynamicObstacle ob : obstacles) {
            if (ob.validTo() < fromTick) {
                // PHASE-26: expired prediction is not "safe"; last-known inflated volume is risk
                try {
                    long hi = (long) Math.floor(ob.validTo());
                    if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                    AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                    double err = ob.errorAt(hi);
                    if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                    if (last != null && Double.isFinite(err)) {
                        if (last.minX() - err <= bMaxX && last.maxX() + err >= bMinX
                                && last.minY() - err <= bMaxY && last.maxY() + err >= bMinY
                                && last.minZ() - err <= bMaxZ && last.maxZ() + err >= bMinZ)
                            return "obstacle prediction expired at wait position";
                    }
                } catch (RuntimeException ex) {
                    return "obstacle expired and bounds unknown";
                }
                continue;
            }
            if (ob.validFrom() > fromTick + waitTicks) continue; // irrelevant
            // check every tick of the wait against the obstacle's swept bounds (conservative):
            double[] obBounds = obBoundsScratch;
            try { ob.boundsOverBox(fromTick, fromTick + waitTicks, obBounds); }
            catch (RuntimeException e) { return "bounds"; }
            // PHASE-35: boundsOver already includes the prediction error envelope. The extra
            // inflation below is CONSERVATIVE (counts the error twice). It is kept deliberately:
            // removing it lets the A* planner emit long initial WAITs whose shifted schedule is
            // rejected by the Phase-26 start gate when a fresh observation is UNKNOWN (20-tick
            // horizon). SIPP safe intervals use the single-inflation volume instead.
            double err = ob.maxErrorOver(fromTick, fromTick + waitTicks);
            if (!Double.isFinite(err)) return "error";
            if (obBounds[0] - err <= bMaxX && obBounds[3] + err >= bMinX
                    && obBounds[1] - err <= bMaxY && obBounds[4] + err >= bMinY
                    && obBounds[2] - err <= bMaxZ && obBounds[5] + err >= bMinZ)
                return "obstacle enters player volume during wait";
        }
        return null;
    }

    /** PHASE-32: read-only wrapper for differential tests (same check the search uses). */
    public boolean dynamicSafe(Action action, long startTick, List<DynamicObstacle> obstacles,
                               long predictionWindowEnd) {
        return validateDynamic(action, startTick, obstacles, predictionWindowEnd) == null;
    }

    /** Per-interval dynamic CCD over an action trajectory; null when fully proven safe. */
    private String validateDynamic(Action action, long startTick, List<DynamicObstacle> obstacles,
                                   long predictionWindowEnd) {
        var samples = action.trajectory().samples();
        if (samples.size() < 2) return "short trajectory";
        var body = profile.collisionShape();
        // PHASE-38 step 3b: horizon check before any broad-phase work. The per-interval loop
        // below rejects the action when any interval end exceeds the prediction window; the
        // latest interval end is the largest sample tick, so one scan over the ticks is enough.
        for (int i = 1; i < samples.size(); i++) {
            if (startTick + samples.get(i).tick() > predictionWindowEnd)
                return "interval beyond window";
        }
        // With no dynamic obstacles the per-interval loop below has no obstacle work left, so
        // the whole trajectory broad phase can be skipped (identical verdict: null).
        if (obstacles == null || obstacles.isEmpty()) return null;
        // broad phase per action: trajectory swept AABB on the absolute time axis. Computed in
        // doubles (no AABB/Vector3 per sample); the box of a BoxShape body at a sample position
        // is the local box translated by the position.
        double lMinX, lMinY, lMinZ, lMaxX, lMaxY, lMaxZ;
        if (body instanceof io.geopath3d.geometry.BoxShape bs) {
            var lb = bs.box();
            lMinX = lb.minX(); lMinY = lb.minY(); lMinZ = lb.minZ();
            lMaxX = lb.maxX(); lMaxY = lb.maxY(); lMaxZ = lb.maxZ();
        } else {
            var lb = body.worldBounds(Transform3D.IDENTITY);
            lMinX = lb.minX(); lMinY = lb.minY(); lMinZ = lb.minZ();
            lMaxX = lb.maxX(); lMaxY = lb.maxY(); lMaxZ = lb.maxZ();
        }
        double tMinX = Double.POSITIVE_INFINITY, tMinY = Double.POSITIVE_INFINITY, tMinZ = Double.POSITIVE_INFINITY;
        double tMaxX = Double.NEGATIVE_INFINITY, tMaxY = Double.NEGATIVE_INFINITY, tMaxZ = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < samples.size(); i++) {
            var p = samples.get(i).position();
            double x = p.x(), y = p.y(), z = p.z();
            tMinX = Math.min(tMinX, lMinX + x); tMinY = Math.min(tMinY, lMinY + y); tMinZ = Math.min(tMinZ, lMinZ + z);
            tMaxX = Math.max(tMaxX, lMaxX + x); tMaxY = Math.max(tMaxY, lMaxY + y); tMaxZ = Math.max(tMaxZ, lMaxZ + z);
        }
        List<DynamicObstacle> relevant = relevantScratch;
        relevant.clear();
        long actionEnd = startTick + action.ticks();
        for (DynamicObstacle ob : obstacles) {
            // PHASE-26: an EXPIRED prediction is never extrapolated into "safe". If the obstacle's
            // window ended before the action, its last-known volume (inflated by its error bound)
            // remains a risk region: we cannot prove the entity left. Only obstacles whose
            // last-known volume does not intersect the trajectory are skipped.
            if (ob.validTo() < startTick) {
                try {
                    // last-known volume = the obstacle's pose at the END of its validity window
                    // (not the sweep over its whole history, which would wrongly keep a moving
                    // entity blocking every place it ever visited).
                    long hi = (long) Math.floor(ob.validTo());
                    if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                    AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                    double err = ob.errorAt(hi);
                    if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                    if (last != null && Double.isFinite(err)) {
                        if (last.minX() - err <= tMaxX && last.maxX() + err >= tMinX
                                && last.minY() - err <= tMaxY && last.maxY() + err >= tMinY
                                && last.minZ() - err <= tMaxZ && last.maxZ() + err >= tMinZ)
                            return "obstacle prediction expired before action";
                    }
                } catch (RuntimeException ex) {
                    return "obstacle expired and bounds unknown";
                }
                continue;
            }
            if (ob.validFrom() > actionEnd) continue; // not yet relevant
            try {
                double[] obB = obBoundsScratch;
                ob.boundsOverBox(Math.max(ob.validFrom(), startTick),
                        Math.min(ob.validTo(), actionEnd), obB);
                if (!(obB[0] <= tMaxX && obB[3] >= tMinX
                        && obB[1] <= tMaxY && obB[4] >= tMinY
                        && obB[2] <= tMaxZ && obB[5] >= tMinZ)) continue; // spatially irrelevant
            } catch (RuntimeException ignored) { }
            relevant.add(ob);
        }
        if (relevant.isEmpty()) return null;
        for (int i = 0; i + 1 < samples.size(); i++) {
            long t0 = startTick + samples.get(i).tick();
            long t1 = startTick + samples.get(i + 1).tick();
            if (t1 > predictionWindowEnd) return "interval beyond window";
            Vector3 pa = samples.get(i).position();
            Vector3 pb = samples.get(i + 1).position();
            Vector3 v = pb.subtract(pa);
            for (DynamicObstacle ob : relevant) {
                // per-obstacle window: only reject when the interval genuinely exceeds it
                if (t1 > ob.validTo() || t0 < ob.validFrom()) return "obstacle window";
                DynamicSweepResult r = detector.sweep(body, Transform3D.translation(pa), v, ob, t0, t1,
                        ContactPolicy.ALLOW_TOUCHING);
                if (!r.supported()) return "ccd unsupported: " + r.reason();
                if (r.collides(ContactPolicy.ALLOW_TOUCHING)) { if (System.getProperty("phase25.debug") != null) System.out.println("[p25dbg] REJECT edge parentTick=" + startTick + " from=" + samples.get(0).position() + " to=" + samples.get(samples.size()-1).position()); return "collides"; }
            }
        }
        return null;
    }

    private double heuristic(Vector3 pos, Vector3 goal) {
        if (cfg.mode() == Mode.DIJKSTRA) return 0;
        return Math.ceil(pos.distance(goal) / Math.max(1e-9, cfg.maxDisplacementPerTick()));
    }


    // ------------------------------------------------------------------------------------
    // PHASE-30: audit-only accumulator (never consulted by the search).
    // ------------------------------------------------------------------------------------
    private final P30Audit audit = new P30Audit();

    private static final class P30Audit {
        int expanded, generated, pushes, pops, reopened, dominated, stalePops, devCount;
        double devSum, devMax;
        Map<Key, Double> best;

        void reset() {
            expanded = generated = pushes = pops = reopened = dominated = stalePops = devCount = 0;
            devSum = devMax = 0;
            best = null;
        }

        Diagnostics finish() {
            if (best == null) return new Diagnostics(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            Map<String, Integer> q3 = new HashMap<>();
            Map<String, Integer> q2 = new HashMap<>();
            java.util.Set<Long> ticks = new java.util.HashSet<>();
            for (Key k : best.keySet()) {
                ticks.add(k.tick);
                String s3 = k.qx + "," + k.qy + "," + k.qz;
                q3.merge(s3, 1, Integer::sum);
                String s2 = Math.round(k.qx / 1e7) + "," + Math.round(k.qy / 1e7) + "," + Math.round(k.qz / 1e7);
                q2.merge(s2, 1, Integer::sum);
            }
            int dup3 = 0, dup2 = 0;
            for (int c : q3.values()) dup3 += c - 1;
            for (int c : q2.values()) dup2 += c - 1;
            return new Diagnostics(expanded, generated, q3.size(), 0, reopened, pushes, pops,
                    stalePops, dominated, q3.size(), dup3, q2.size(), dup2, best.size(), ticks.size(),
                    devCount == 0 ? 0 : devSum / devCount, devMax, best.size());
        }
    }
}
