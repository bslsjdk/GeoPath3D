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
 * PHASE-25: time-expanded action planner (reference implementation).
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
public final class TemporalActionPlanner {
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

    private volatile Diagnostics lastDiagnostics = new Diagnostics(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);

    /** PHASE-30: diagnostics of the most recent plan() call. */
    public Diagnostics diagnostics() { return lastDiagnostics; }

    /** PHASE-30 audit helper: state snapshot (position, tick, g) of the most recent plan. */
    public record StateEntry(Vector3 pos, long tick, double g) {}
    private volatile List<StateEntry> lastStates = List.of();
    public List<StateEntry> lastStates() { return lastStates; }

    private static final class Key {
        final Vector3 pos; final long tick;
        Key(Vector3 p, long t) { this.pos = p; this.tick = t; }
        @Override public boolean equals(Object o) {
            return o instanceof Key k && k.tick == tick && k.pos.equals(pos);
        }
        @Override public int hashCode() { return pos.hashCode() * 31 + Long.hashCode(tick); }
    }

    private static final class Node {
        final Key key; final double g; final Node parent; final Action via; final int waitTicks;
        Node(Key k, double g, Node parent, Action via, int waitTicks) {
            this.key = k; this.g = g; this.parent = parent; this.via = via; this.waitTicks = waitTicks;
        }
    }

    private final ActionMotionChecker checker;
    private final MovementProfile profile;
    private final CollisionWorld world;
    private final Config cfg;
    private final DynamicCollisionDetector detector = new DynamicCollisionDetector();
    /** PHASE-27: WAIT actions per plan, per position: one simulation builds all durations. */
    private final java.util.Map<String, Action[]> waitCache = new java.util.HashMap<>();
    private SupportModel support;
    private String lastDynReason;

    public TemporalActionPlanner(ActionMotionChecker checker, MovementProfile profile,
                                 EnvironmentSnapshot env, Config cfg) {
        this.checker = checker;
        this.profile = profile;
        this.world = new CollisionWorld(env);
        this.cfg = cfg;
    }

    public Result plan(Vector3 start, Vector3 goal, long startTick,
                       List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        audit.reset();
        waitCache.clear();
        try {
            return planInternal(start, goal, startTick, obstacles, predictionWindowEnd);
        } finally {
            lastDiagnostics = audit.finish();
            if (audit.best != null) {
                List<StateEntry> snapshot = new ArrayList<>(audit.best.size());
                for (Map.Entry<Key, Double> e : audit.best.entrySet())
                    snapshot.add(new StateEntry(e.getKey().pos, e.getKey().tick, e.getValue()));
                lastStates = snapshot;
            } else lastStates = List.of();
        }
    }

    private Result planInternal(Vector3 start, Vector3 goal, long startTick,
                                List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        if (start == null || goal == null || obstacles == null) {
            return new Result(null, -1, false, "arguments required", new Stats(0, 0, 0, 0, 0, 0, 0, 0));
        }
        long searchStart = System.nanoTime();
        // PHASE-42: skip WAIT transitions when every obstacle provably stays time-invariant over
        // the search window (same rule as CompactTemporalActionPlanner; default false for
        // unknown/custom obstacles).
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
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingDouble(n -> f(n, goal)));
        Map<Key, Double> best = new HashMap<>();
        Node startNode = new Node(new Key(start, startTick), 0, null, null, 0);
        open.add(startNode);
        best.put(startNode.key, 0.0);

        int expanded = 0, generated = 0, waitTransitions = 0, dynamicChecks = 0, unsupported = 0, openPeak = 0;
        audit.best = best;
        long tGen = 0, tDyn = 0, tWait = 0;
        Node goalNode = null;
        Map<Vector3, Boolean> supportCache = new HashMap<>();

        while (!open.isEmpty() && expanded < cfg.maxExpansions()) {
            openPeak = Math.max(openPeak, open.size());
            Node cur = open.poll();
            audit.pops++;
            if (cur.g > best.getOrDefault(cur.key, Double.POSITIVE_INFINITY) + 1e-12) { audit.stalePops++; continue; }
            expanded++;
            audit.expanded = expanded;
            if (cur.key.pos.distance(goal) <= 0.35 && Math.abs(cur.key.pos.y() - goal.y()) <= 0.35) {
                goalNode = cur;
                break; // optimal stop: h admissible (see class doc)
            }
            // --- expansion 1: action edges (8-neighbour grid + step up/down like phase22 planner) ---
            for (double dx = -1; dx <= 1; dx++) {
                for (double dz = -1; dz <= 1; dz++) {
                    if (dx == 0 && dz == 0) continue;
                    for (double dy : new double[]{0, 1, -1}) {
                        Vector3 target = PlanningLattice.neighbor(start, cur.key.pos, dx, dy, dz);
                        long tg0 = System.nanoTime();
                        MoveCheck mc = checker.check(cur.key.pos, target);
                        audit.generated++;
                        tGen += System.nanoTime() - tg0;
                        generated++;
                        if (!mc.allowed() || mc.action() == null) { if (!mc.allowed()) unsupported++; continue; }
                        Action action = mc.action();
                        double dev = action.end().distance(target);
                        audit.devSum += dev; audit.devCount++; if (dev > audit.devMax) audit.devMax = dev;
                        int duration = action.ticks();
                        long tArrive = cur.key.tick + duration;
                        if (tArrive > predictionWindowEnd) { unsupported++; continue; }
                        // support at endpoint
                        boolean sup = supportCache.computeIfAbsent(target,
                                p -> support.isSupported(profile, p));
                        if (!sup) continue;
                        // dynamic CCD over the whole action trajectory on the absolute time axis
                        long td0 = System.nanoTime();
                        var dyn = validateDynamic(action, cur.key.tick, obstacles, predictionWindowEnd);
                        tDyn += System.nanoTime() - td0;
                        dynamicChecks++;
                        if (dyn != null) { unsupported++; if (lastDynReason == null) lastDynReason = dyn + " tick=" + cur.key.tick + " action=" + action.kind(); continue; }
                        double ng = cur.g + duration;
                        Key nk = new Key(target, tArrive);
                        Double old = best.get(nk);
                        if (old == null || ng < old - 1e-12) {
                            if (old != null) audit.reopened++;
                            best.put(nk, ng);
                            if (System.getProperty("phase25.debug") != null) System.out.println("[p25dbg] ACCEPT edge parentTick=" + cur.key.tick + " to=" + action.end() + " arrive=" + tArrive);
                            open.add(new Node(nk, ng, cur, action, 0));
                            audit.pushes++;
                        } else audit.dominated++;
                    }
                }
            }
            // --- expansion 1b: direct action to the exact goal when it is close ---
            {
                double gdx = goal.x() - cur.key.pos.x(), gdz = goal.z() - cur.key.pos.z();
                double nlx = start.x() + Math.rint(goal.x() - start.x());
                double nly = start.y() + Math.rint(goal.y() - start.y());
                double nlz = start.z() + Math.rint(goal.z() - start.z());
                boolean goalOnLattice = new Vector3(nlx, nly, nlz).distance(goal) <= 0.35;
                if (!goalOnLattice && Math.hypot(gdx, gdz) <= 1.5 && Math.abs(goal.y() - cur.key.pos.y()) <= 1.5) {
                    MoveCheck mc = checker.check(cur.key.pos, goal);
                    generated++;
                    if (mc.allowed() && mc.action() != null) {
                        Action action = mc.action();
                        int duration = action.ticks();
                        long tArrive = cur.key.tick + duration;
                        if (tArrive <= predictionWindowEnd) {
                            var dyn = validateDynamic(action, cur.key.tick, obstacles, predictionWindowEnd);
                            dynamicChecks++;
                            if (dyn == null) {
                                double ng = cur.g + duration;
                                Key nk = new Key(goal, tArrive);
                                Double old = best.get(nk);
                                if (old == null || ng < old - 1e-12) {
                                    best.put(nk, ng);
                                    open.add(new Node(nk, ng, cur, action, 0));
                                    audit.pushes++;
                                } else audit.dominated++;
                            }
                        }
                    }
                }
            }
            // --- expansion 2: WAIT edge (only from real supported rest; bounded; granular) ---
            if (cfg.allowWait()) {
                boolean rest = supportCache.computeIfAbsent(cur.key.pos, p -> support.isSupported(profile, p));
                if (rest && cfg.maxWaitTicks() > 0 && !obstacles.isEmpty() && !timeInvariantObstacles) {
                    int wait = cfg.waitGranularity();
                    while (wait <= cfg.maxWaitTicks()) {
                        long tAfter = cur.key.tick + wait;
                        if (tAfter > predictionWindowEnd) break;
                        long tw0 = System.nanoTime();
                        var wres = waitSafe(cur.key.pos, cur.key.tick, wait, obstacles, predictionWindowEnd);
                        tWait += System.nanoTime() - tw0;
                        dynamicChecks++;
                        if (wres != null) {
                            // wait safety is monotone in the wait length: the whole interval
                            // [T, T+w] is checked, so if it is unsafe at w every longer wait is
                            // unsafe too (the same bad tick is included). Stop here.
                            break;
                        }
                        if (wres == null) {
                            // PHASE-27: a proven WAIT is a REAL executable action, not an
                            // invisible time jump: build the grounded rest macro and attach it.
                            Action[] waits = waitCache.computeIfAbsent(
                                    cur.key.pos.x() + "," + cur.key.pos.y() + "," + cur.key.pos.z(),
                                    k -> io.geopath3d.action.WaitAction.buildPrefixes(
                                            profile, world, cur.key.pos, cfg.maxWaitTicks()));
                            Action waitAction = waits != null && wait <= waits.length ? waits[wait - 1] : null;
                            if (waitAction != null) {
                                waitTransitions++;
                                double ng = cur.g + wait;
                                Key nk = new Key(cur.key.pos, tAfter);
                                Double old = best.get(nk);
                                audit.generated++;
                                if (old == null || ng < old - 1e-12) {
                                    if (old != null) audit.reopened++;
                                    best.put(nk, ng);
                                    open.add(new Node(nk, ng, cur, waitAction, wait));
                                    audit.pushes++;
                                } else audit.dominated++;
                            }
                        }
                        wait += cfg.waitGranularity();
                    }
                }
            }
        }
        if (goalNode == null) {
            return new Result(null, -1, false, "no time-expanded path within budget (unsupported=" + unsupported
                    + " dynamicChecks=" + dynamicChecks + " expanded=" + expanded + " states=" + best.size()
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
            return new Result(rest.withValidation(vr0), goalNode.key.tick, true, null,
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
        TimedPath timed = TimedPath.of(validated, startTick, goalNode.key.tick, DynamicRevision.current());
        return new Result(validated, goalNode.key.tick, true, null,
                new Stats(expanded, generated, waitTransitions, dynamicChecks, unsupported, openPeak,
                        best.keySet().size(), (int) best.keySet().stream().map(k -> k.tick).distinct().count(),
                        tGen, tDyn, tWait, overhead, tRev), timed);
    }

    /** Returns null when the WHOLE wait is proven safe, else a reason string. */
    private String waitSafe(Vector3 pos, long fromTick, int waitTicks, List<DynamicObstacle> obstacles,
                            long predictionWindowEnd) {
        if (!support.isSupported(profile, pos)) return "no support";
        var body = profile.collisionShape();
        var r0 = world.testCollision(body, Transform3D.translation(pos));
        if (!r0.supported() || world.defaultPolicy().isCollision(r0.state())) return "start blocked";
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
                        AABB inflated = new AABB(
                                new Vector3(last.minX() - err, last.minY() - err, last.minZ() - err),
                                new Vector3(last.maxX() + err, last.maxY() + err, last.maxZ() + err));
                        if (body.worldBounds(Transform3D.translation(pos)).intersects(inflated))
                            return "obstacle prediction expired at wait position";
                    }
                } catch (RuntimeException ex) {
                    return "obstacle expired and bounds unknown";
                }
                continue;
            }
            if (ob.validFrom() > fromTick + waitTicks) continue; // irrelevant
            // check every tick of the wait against the obstacle's swept bounds (conservative):
            AABB obBounds;
            try { obBounds = ob.boundsOver(fromTick, fromTick + waitTicks); }
            catch (RuntimeException e) { return "bounds"; }
            AABB bodyAt = body.worldBounds(Transform3D.translation(pos));
            // PHASE-35: boundsOver already includes the prediction error envelope. The extra
            // inflation below is CONSERVATIVE (counts the error twice). It is kept deliberately:
            // removing it lets the A* planner emit long initial WAITs whose shifted schedule is
            // rejected by the Phase-26 start gate when a fresh observation is UNKNOWN (20-tick
            // horizon). SIPP safe intervals use the single-inflation volume instead.
            double err = ob.maxErrorOver(fromTick, fromTick + waitTicks);
            if (!Double.isFinite(err)) return "error";
            AABB inflated = new AABB(
                    new Vector3(obBounds.minX() - err, obBounds.minY() - err, obBounds.minZ() - err),
                    new Vector3(obBounds.maxX() + err, obBounds.maxY() + err, obBounds.maxZ() + err));
            if (bodyAt.intersects(inflated)) return "obstacle enters player volume during wait";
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
        // broad phase per action: trajectory swept AABB on the absolute time axis
        AABB trajBounds = null;
        for (var smp : samples) {
            AABB b = body.worldBounds(Transform3D.translation(smp.position()));
            trajBounds = trajBounds == null ? b : trajBounds.union(b);
        }
        List<DynamicObstacle> relevant = new ArrayList<>();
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
                        AABB inflated = new AABB(
                                new Vector3(last.minX() - err, last.minY() - err, last.minZ() - err),
                                new Vector3(last.maxX() + err, last.maxY() + err, last.maxZ() + err));
                        if (inflated.intersects(trajBounds)) return "obstacle prediction expired before action";
                    }
                } catch (RuntimeException ex) {
                    return "obstacle expired and bounds unknown";
                }
                continue;
            }
            if (ob.validFrom() > actionEnd) continue; // not yet relevant
            try {
                AABB obB = ob.boundsOver(Math.max(ob.validFrom(), startTick),
                        Math.min(ob.validTo(), actionEnd));
                if (obB != null && !obB.intersects(trajBounds)) continue; // spatially irrelevant
            } catch (RuntimeException ignored) { }
            relevant.add(ob);
        }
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

    private double f(Node n, Vector3 goal) {
        double h = cfg.mode() == Mode.DIJKSTRA ? 0
                : Math.ceil(n.key.pos.distance(goal) / Math.max(1e-9, cfg.maxDisplacementPerTick()));
        return n.g + h;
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
            Map<Vector3, Integer> exact = new HashMap<>();
            Map<String, Integer> q3 = new HashMap<>();
            Map<String, Integer> q2 = new HashMap<>();
            Map<String, Integer> q3Tick = new HashMap<>();
            Map<String, Integer> q2Tick = new HashMap<>();
            java.util.Set<Long> ticks = new java.util.HashSet<>();
            for (Key k : best.keySet()) {
                ticks.add(k.tick);
                exact.merge(k.pos, 1, Integer::sum);
                String s3 = q3(k.pos), s2 = q2(k.pos);
                q3.merge(s3, 1, Integer::sum);
                q2.merge(s2, 1, Integer::sum);
                q3Tick.merge(s3 + "@" + k.tick, 1, Integer::sum);
                q2Tick.merge(s2 + "@" + k.tick, 1, Integer::sum);
            }
            int dup3 = 0, dup2 = 0;
            for (int c : q3.values()) dup3 += c - 1;
            for (int c : q2.values()) dup2 += c - 1;
            int dupTick3 = 0, dupTick2 = 0;
            for (int c : q3Tick.values()) dupTick3 += c - 1;
            for (int c : q2Tick.values()) dupTick2 += c - 1;
            int exactCount = best.size();
            return new Diagnostics(expanded, generated, exact.size(), dupTick3, reopened, pushes, pops,
                    stalePops, dominated, q3.size(), dup3, q2.size(), dup2, exactCount, ticks.size(),
                    devCount == 0 ? 0 : devSum / devCount, devMax, best.size());
        }

        private static String q3(Vector3 p) {
            return Math.round(p.x() * 1000) + "," + Math.round(p.y() * 1000) + "," + Math.round(p.z() * 1000);
        }

        private static String q2(Vector3 p) {
            return Math.round(p.x() * 100) + "," + Math.round(p.y() * 100) + "," + Math.round(p.z() * 100);
        }
    }
}
