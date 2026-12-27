package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.collision.DynamicSweepResult;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.dynamic.MotionSegment;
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
 * PHASE-32: compact SIPP (safe-interval path planning) over ACTION MACROS.
 * Optimized variant of {@link SippActionPlanner}, which remains the differential reference.
 * Merged with the Phase-27 explicit WAIT / TimedPath semantics.
 *
 * State identity = (1e-9 quantized rest position, safe-interval index); the per-position
 * safe-interval cache is keyed by the same quantized position. Every collision check, action
 * generation (including the real WaitAction), dynamic validation and path reconstruction
 * still uses the REAL physical coordinates stored in each node.
 *
 * PHASE-26 reference: SIPP (safe-interval path planning) over ACTION MACROS.
 *
 * State = (rest position, safe interval index, arrival tick). A safe interval of a rest position
 * is a maximal tick range [start, end] during which the player's resting collision box at that
 * position does not intersect any obstacle's (error-inflated) swept volume. Because actions are
 * duration-bearing macros, each edge computes:
 *  - the feasible departure tick range inside the current safe interval (source must be safe
 *    during the wait from the arrival tick to the chosen departure),
 *  - the FULL action-time collision profile (per-interval dynamic CCD for the whole macro),
 *  - the arrival tick = departure + action.ticks(),
 *  - the target's safe interval containing the arrival tick (must exist),
 *  - whether WAIT at the source is allowed (real ground rest + full wait interval safe).
 *
 * Only enabled after a differential check against the time-expanded Dijkstra reference: if SIPP
 * disagrees on any generated case, the reference implementation stays authoritative.
 */
public final class CompactSippActionPlanner {
    public record Config(int maxExpansions, int maxWaitTicks, int departureGranularity,
                         double maxDisplacementPerTick) {}

    public record Result(Path path, long arrivalTick, boolean success, String reason, int expanded,
                         int generated, int safeIntervals, int waitTransitions, TimedPath timedPath) {
        /** Compatibility constructor. */
        public Result(Path path, long arrivalTick, boolean success, String reason, int expanded,
                      int generated, int safeIntervals, int waitTransitions) {
            this(path, arrivalTick, success, reason, expanded, generated, safeIntervals, waitTransitions, null);
        }
    }

    /**
     * PHASE-31: SIPP state-space diagnostics (audit only; never changes search decisions).
     */
    public record Diagnostics(
            int expandedStates, int generatedStates, int uniquePositionStates, int uniqueIntervals,
            int duplicateStates, int reopenedStates, int queuePushes, int queuePops, int stalePops,
            int dominatedStates, int dynamicChecks, int waitTransitions, int positionStates,
            int distinctTicks, int quantizedPositions1e9, int duplicateStates1e9,
            int quantizedPositions1e3, int duplicateStates1e3,
            int safeIntervalComputations, long safeIntervalTicks, int intervalPositions,
            double meanEndDeviation, double maxEndDeviation, int bestSize, int intervalCount) {
        public String toJson() {
            return "{\"expandedStates\":" + expandedStates
                    + ",\"generatedStates\":" + generatedStates
                    + ",\"uniquePositionStates\":" + uniquePositionStates
                    + ",\"uniqueIntervals\":" + uniqueIntervals
                    + ",\"duplicateStates\":" + duplicateStates
                    + ",\"reopenedStates\":" + reopenedStates
                    + ",\"queuePushes\":" + queuePushes
                    + ",\"queuePops\":" + queuePops
                    + ",\"stalePops\":" + stalePops
                    + ",\"dominatedStates\":" + dominatedStates
                    + ",\"dynamicChecks\":" + dynamicChecks
                    + ",\"waitTransitions\":" + waitTransitions
                    + ",\"positionStates\":" + positionStates
                    + ",\"distinctTicks\":" + distinctTicks
                    + ",\"quantizedPositions1e9\":" + quantizedPositions1e9
                    + ",\"duplicateStates1e9\":" + duplicateStates1e9
                    + ",\"quantizedPositions1e3\":" + quantizedPositions1e3
                    + ",\"duplicateStates1e3\":" + duplicateStates1e3
                    + ",\"safeIntervalComputations\":" + safeIntervalComputations
                    + ",\"safeIntervalTicks\":" + safeIntervalTicks
                    + ",\"intervalPositions\":" + intervalPositions
                    + ",\"meanEndDeviation\":" + meanEndDeviation
                    + ",\"maxEndDeviation\":" + maxEndDeviation
                    + ",\"bestSize\":" + bestSize
                    + ",\"intervalCount\":" + intervalCount + "}";
        }
    }

    public record StateEntry(Vector3 pos, int interval, long tick, double g) {}

    private volatile Diagnostics lastDiagnostics = new Diagnostics(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    private volatile List<StateEntry> lastStates = List.of();
    public Diagnostics diagnostics() { return lastDiagnostics; }
    public List<StateEntry> lastStates() { return lastStates; }

    private static final double QSCALE = 1e9;
    private static long q(double v) { return Math.round(v * QSCALE); }

    /** Quantized physical position used only as a state/cache identity. */
    private record QPos(long x, long y, long z) {
        static QPos of(Vector3 p) { return new QPos(q(p.x()), q(p.y()), q(p.z())); }
    }

    private static final class Key {
        final long qx, qy, qz; final int interval;
        Key(long x, long y, long z, int i) { qx = x; qy = y; qz = z; interval = i; }
        @Override public boolean equals(Object o) {
            return o instanceof Key k && k.interval == interval && k.qx == qx && k.qy == qy && k.qz == qz;
        }
        @Override public int hashCode() {
            long h = qx * 0x9E3779B97F4A7C15L;
            h = (h ^ qy) * 0xBF58476D1CE4E5B9L;
            h = (h ^ qz) * 0x94D049BB133111EBL;
            return Long.hashCode(h ^ interval) * 31 + interval;
        }
    }

    private static final class Node {
        final Key key; final long tick; final double g; final Vector3 pos; final Node parent; final Action via; final int wait;
        Node(Key k, long t, double g, Vector3 p, Node par, Action v, int w) {
            key = k; tick = t; this.g = g; pos = p; parent = par; via = v; wait = w;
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

    public CompactSippActionPlanner(ActionMotionChecker checker, MovementProfile profile,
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
            if (audit.best != null && audit.intervals != null) {
                List<StateEntry> snap = new ArrayList<>(audit.best.size());
                for (Map.Entry<Key, Double> e : audit.best.entrySet()) {
                    Node n = audit.nodes.get(e.getKey());
                    long tick = n == null ? -1 : n.tick;
                    snap.add(new StateEntry(n == null ? null : n.pos, e.getKey().interval, tick, e.getValue()));
                }
                lastStates = snap;
            } else lastStates = List.of();
        }
    }

    private Result planInternal(Vector3 start, Vector3 goal, long startTick,
                                List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        if (start == null || goal == null || obstacles == null)
            return new Result(null, -1, false, "arguments required", 0, 0, 0, 0);
        support = new SupportModel(world, world.defaultPolicy());
        if (profile.requiresGroundSupport() && !support.isSupported(profile, start))
            return new Result(null, -1, false, "start position lacks ground support", 0, 0, 0, 0);
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingDouble(
                n -> n.g + Math.ceil(n.pos.distance(goal) / Math.max(1e-9, cfg.maxDisplacementPerTick()))));
        Map<Key, Double> best = new HashMap<>();
        Map<QPos, List<long[]>> intervals = new HashMap<>();
        List<long[]> startIntervals = safeIntervals(start, startTick, predictionWindowEnd, obstacles);
        intervals.put(QPos.of(start), startIntervals);
        int startInterval = -1;
        for (int i = 0; i < startIntervals.size(); i++)
            if (startIntervals.get(i)[0] <= startTick && startTick <= startIntervals.get(i)[1]) startInterval = i;
        if (startInterval < 0) return new Result(null, -1, false, "start unsafe at startTick", 0, 0, 0, 0);
        Node s0 = new Node(new Key(q(start.x()), q(start.y()), q(start.z()), startInterval), startTick, 0, start, null, null, 0);
        open.add(s0);
        best.put(s0.key, 0.0);
        int expanded = 0, generated = 0, waitTransitions = 0, intervalCount = startIntervals.size();
        Node goalNode = null;
        audit.best = best; audit.intervals = intervals; audit.nodes = new HashMap<>();

        while (!open.isEmpty() && expanded < cfg.maxExpansions()) {
            Node cur = open.poll();
            audit.pops++;
            if (cur.g > best.getOrDefault(cur.key, Double.POSITIVE_INFINITY) + 1e-12) { audit.stalePops++; continue; }
            expanded++;
            audit.expanded = expanded;
            if (cur.pos.distance(goal) <= 0.35 && Math.abs(cur.pos.y() - goal.y()) <= 0.35) {
                goalNode = cur;
                break;
            }
            long[] curInterval = intervals.get(new QPos(cur.key.qx, cur.key.qy, cur.key.qz)).get(cur.key.interval);
            // WAIT inside the current safe interval: move arrival tick forward without moving
            if (cfg.maxWaitTicks() > 0 && cur.tick + 1 <= curInterval[1]) {
                long dep = Math.min(curInterval[1], cur.tick + cfg.maxWaitTicks());
                for (long t = cur.tick + cfg.departureGranularity(); t <= dep; t += cfg.departureGranularity()) {
                    int waitTicks = (int) (t - cur.tick);
                    // PHASE-27: SIPP wait is a REAL executable WAIT action at the grounded rest
                    // position (zero displacement, zero control), never an invisible time jump.
                    Action[] waits = waitCache.computeIfAbsent(
                            cur.pos.x() + "," + cur.pos.y() + "," + cur.pos.z(),
                            k -> io.geopath3d.action.WaitAction.buildPrefixes(
                                    profile, world, cur.pos, cfg.maxWaitTicks()));
                    Action waitAction = waits != null && waitTicks <= waits.length ? waits[waitTicks - 1] : null;
                    if (waitAction == null) continue;
                    waitTransitions++;
                    double ng = cur.g + waitTicks;
                    Key nk = new Key(cur.key.qx, cur.key.qy, cur.key.qz, cur.key.interval);
                    Node n = new Node(nk, t, ng, cur.pos, cur, waitAction, waitTicks);
                    audit.generated++;
                    if (ng < best.getOrDefault(nk, Double.POSITIVE_INFINITY) - 1e-12) {
                        if (best.containsKey(nk)) audit.reopened++;
                        best.put(nk, ng);
                        audit.nodes.put(nk, n);
                        open.add(n);
                        audit.pushes++;
                    } else audit.dominated++;
                }
            }
            // action edges from the current rest position
            java.util.List<Vector3> targets = new java.util.ArrayList<>(27);
            for (double dx = -1; dx <= 1; dx++)
                for (double dz = -1; dz <= 1; dz++) {
                    if (dx == 0 && dz == 0) continue;
                    for (double dy : new double[]{0, 1, -1})
                        targets.add(PlanningLattice.neighbor(start, cur.pos, dx, dy, dz));
                }
            double nlx = start.x() + Math.rint(goal.x() - start.x());
            double nly = start.y() + Math.rint(goal.y() - start.y());
            double nlz = start.z() + Math.rint(goal.z() - start.z());
            boolean goalOnLattice = new Vector3(nlx, nly, nlz).distance(goal) <= 0.35;
            if (!goalOnLattice && Math.hypot(goal.x() - cur.pos.x(), goal.z() - cur.pos.z()) <= 1.5
                    && Math.abs(goal.y() - cur.pos.y()) <= 1.5) targets.add(goal);
            for (Vector3 target : targets) {
                        MoveCheck mc = checker.check(cur.pos, target);
                        generated++;
                        audit.generated++;
                        if (!mc.allowed() || mc.action() == null) continue;
                        Action action = mc.action();
                        double dev = action.end().distance(target);
                        audit.devSum += dev; audit.devCount++; if (dev > audit.devMax) audit.devMax = dev;
                        if (!support.isSupported(profile, target)) continue;
                        List<long[]> tgtIntervals = intervals.computeIfAbsent(QPos.of(target),
                                qp -> { audit.intervalComputations++; audit.intervalTicks += Math.max(0, predictionWindowEnd - startTick + 1); return safeIntervals(target, startTick, predictionWindowEnd, obstacles); });
                        intervalCount += 0; // already counted on first creation below
                        // earliest feasible departure inside the current safe interval:
                        long earliest = cur.tick;
                        long latest = Math.min(curInterval[1], predictionWindowEnd - action.ticks());
                        long chosen = -1;
                        for (long dep = earliest; dep <= latest; dep += Math.max(1, cfg.departureGranularity())) {
                            if (dep < cur.tick) continue;
                            // wait at source from cur.tick to dep must be safe (inside the safe interval)
                            if (dep > curInterval[1]) break;
                            audit.dynChecks++;
                            String dyn = validateDynamic(action, dep, obstacles, predictionWindowEnd);
                            if (dyn != null) continue;
                            long arr = dep + action.ticks();
                            int idx = intervalIndex(tgtIntervals, arr);
                            if (idx < 0) continue;
                            chosen = dep;
                            // PHASE-27: a delayed departure (dep > cur.tick) is a REAL WAIT
                            // before the action. Insert the WAIT node explicitly so the
                            // reconstructed schedule contains the waiting ticks and its total
                            // duration equals the arrival tick (no implicit time gap).
                            Node parent = cur;
                            double baseG = cur.g;
                            if (dep > cur.tick) {
                                int waitTicks = (int) (dep - cur.tick);
                                Action[] waits = waitCache.computeIfAbsent(
                                        cur.pos.x() + "," + cur.pos.y() + "," + cur.pos.z(),
                                        k -> io.geopath3d.action.WaitAction.buildPrefixes(
                                                profile, world, cur.pos, cfg.maxWaitTicks()));
                                Action waitAction = waits != null && waitTicks <= waits.length ? waits[waitTicks - 1] : null;
                                if (waitAction == null) { chosen = -1; break; }
                                Key wk = new Key(cur.key.qx, cur.key.qy, cur.key.qz, cur.key.interval);
                                baseG = cur.g + waitTicks;
                                parent = new Node(wk, dep, baseG, cur.pos, cur, waitAction, waitTicks);
                                Double oldW = best.get(wk);
                                audit.generated++;
                                if (oldW == null || baseG < oldW - 1e-12) {
                                    if (oldW != null) audit.reopened++;
                                    best.put(wk, baseG);
                                    audit.nodes.put(wk, parent);
                                    open.add(parent);
                                    audit.pushes++;
                                } else audit.dominated++;
                            }
                            double ng = baseG + action.ticks();
                            Key nk = new Key(q(target.x()), q(target.y()), q(target.z()), idx);
                            if (ng < best.getOrDefault(nk, Double.POSITIVE_INFINITY) - 1e-12) {
                                if (best.containsKey(nk)) audit.reopened++;
                                best.put(nk, ng);
                                Node nn = new Node(nk, arr, ng, target, parent, action, 0);
                                audit.nodes.put(nk, nn);
                                open.add(nn);
                                audit.pushes++;
                            } else audit.dominated++;
                            break;
                        }
            }
        }
        int actualIntervalCount = 0;
        for (List<long[]> l : intervals.values()) actualIntervalCount += l.size();
        if (goalNode == null)
            return new Result(null, -1, false, "no SIPP path within budget", expanded, generated,
                    actualIntervalCount, waitTransitions);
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
        Path p = Path.ofWithSegments(pts, segs, profile, world.snapshot().revision());
        var vr = new PathValidator(world).validate(p);
        if (!vr.valid())
            return new Result(null, -1, false, "reconstructed path failed static validation",
                    expanded, generated, actualIntervalCount, waitTransitions);
        Path validated = p.withValidation(vr);
        TimedPath timed = TimedPath.of(validated, startTick, goalNode.tick, DynamicRevision.current());
        return new Result(validated, goalNode.tick, true, null, expanded, generated,
                actualIntervalCount, waitTransitions, timed);
    }

    private static int intervalIndex(List<long[]> intervals, long t) {
        for (int i = 0; i < intervals.size(); i++)
            if (intervals.get(i)[0] <= t && t <= intervals.get(i)[1]) return i;
        return -1;
    }

    /** Maximal tick ranges in [fromTick, windowEnd] where resting at pos is collision-free. */
    private List<long[]> safeIntervals(Vector3 pos, long fromTick, long windowEnd,
                                       List<DynamicObstacle> obstacles) {
        List<long[]> out = new ArrayList<>();
        AABB body = profile.collisionShape().worldBounds(Transform3D.translation(pos));
        long openStart = -1;
        for (long t = fromTick; t <= windowEnd; t++) {
            boolean safe = true;
            // at the final tick of the window a resting position is checked as an instant, not
            // as [t, t+1] (which would exceed the prediction window and wrongly mark it unsafe)
            boolean lastTick = t == windowEnd;
            for (DynamicObstacle ob : obstacles) {
                try {
                    if (ob.validTo() < t) {
                        // expired: last-known inflated volume is risk, like the reference planner
                        long hi = (long) Math.floor(ob.validTo());
                        if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                        AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                        double err = ob.errorAt(hi);
                        if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                        if (!Double.isFinite(err)) { safe = false; break; }
                        AABB inflated = inflate(last, err);
                        if (body.intersects(inflated)) { safe = false; break; }
                        continue;
                    }
                    if (ob.validFrom() > t) continue;
                    // PHASE-35: boundsOver is already the error-inflated conservative volume
                    // (DynamicObstacle contract); inflating it again by maxErrorOver counted
                    // the prediction error twice and made safe intervals far too short.
                    AABB b = ob.boundsOver(t, lastTick ? t : t + 1);
                    double err = ob.maxErrorOver(t, lastTick ? t : t + 1);
                    if (!Double.isFinite(err)) { safe = false; break; }
                    if (body.intersects(b)) { safe = false; break; }
                } catch (RuntimeException ex) {
                    safe = false; break;
                }
            }
            if (safe && openStart < 0) openStart = t;
            if (!safe && openStart >= 0) { out.add(new long[]{openStart, t - 1}); openStart = -1; }
        }
        if (openStart >= 0) out.add(new long[]{openStart, windowEnd});
        return out;
    }

    private static AABB inflate(AABB b, double err) {
        return new AABB(
                new Vector3(b.minX() - err, b.minY() - err, b.minZ() - err),
                new Vector3(b.maxX() + err, b.maxY() + err, b.maxZ() + err));
    }

    /** PHASE-31: read-only wrapper for differential tests (same check the search uses). */
    public boolean dynamicSafe(Action action, long startTick, List<DynamicObstacle> obstacles,
                               long predictionWindowEnd) {
        return validateDynamic(action, startTick, obstacles, predictionWindowEnd) == null;
    }

    private String validateDynamic(Action action, long startTick, List<DynamicObstacle> obstacles,
                                   long predictionWindowEnd) {
        var samples = action.trajectory().samples();
        if (samples.size() < 2) return "short trajectory";
        var body = profile.collisionShape();
        AABB trajBounds = null;
        for (var smp : samples) {
            AABB b = body.worldBounds(Transform3D.translation(smp.position()));
            trajBounds = trajBounds == null ? b : trajBounds.union(b);
        }
        long actionEnd = startTick + action.ticks();
        List<DynamicObstacle> relevant = new ArrayList<>();
        for (DynamicObstacle ob : obstacles) {
            if (ob.validTo() < startTick) {
                try {
                    long hi = (long) Math.floor(ob.validTo());
                    if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                    AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                    double err = ob.errorAt(hi);
                    if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                    if (last != null && Double.isFinite(err) && inflate(last, err).intersects(trajBounds))
                        return "obstacle prediction expired before action";
                } catch (RuntimeException ex) { return "obstacle expired and bounds unknown"; }
                continue;
            }
            if (ob.validFrom() > actionEnd) continue;
            try {
                AABB obB = ob.boundsOver(Math.max(ob.validFrom(), startTick), Math.min(ob.validTo(), actionEnd));
                if (obB != null && !obB.intersects(trajBounds)) continue;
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
                if (t1 > ob.validTo() || t0 < ob.validFrom()) return "obstacle window";
                DynamicSweepResult r = detector.sweep(body, Transform3D.translation(pa), v, ob, t0, t1,
                        ContactPolicy.ALLOW_TOUCHING);
                if (!r.supported()) return "ccd unsupported: " + r.reason();
                if (r.collides(ContactPolicy.ALLOW_TOUCHING)) return "collides";
            }
        }
        return null;
    }

    // ------------------------------------------------------------------------------------
    // PHASE-31: audit-only accumulator (never consulted by the search).
    // ------------------------------------------------------------------------------------
    private final P31Audit audit = new P31Audit();

    private static final class P31Audit {
        int expanded, generated, pushes, pops, reopened, dominated, stalePops, devCount;
        int intervalComputations;
        long intervalTicks;
        double devSum, devMax;
        int dynChecks;
        Map<Key, Double> best;
        Map<QPos, List<long[]>> intervals;
        Map<Key, Node> nodes;

        void reset() {
            expanded = generated = pushes = pops = reopened = dominated = stalePops = devCount = 0;
            intervalComputations = 0; intervalTicks = 0; devSum = devMax = 0; dynChecks = 0;
            best = null; intervals = null; nodes = null;
        }

        Diagnostics finish() {
            if (best == null || intervals == null)
                return new Diagnostics(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            Map<String, Integer> q9 = new HashMap<>();
            Map<String, Integer> q3 = new HashMap<>();
            Map<String, Integer> q9Interval = new HashMap<>();
            Map<String, Integer> q3Interval = new HashMap<>();
            java.util.Set<Long> ticks = new java.util.HashSet<>();
            java.util.Set<Vector3> exactPos = new java.util.HashSet<>();
            for (Map.Entry<Key, Double> e : best.entrySet()) {
                Key k = e.getKey();
                Node n = nodes.get(k);
                if (n != null) { ticks.add(n.tick); exactPos.add(n.pos); }
                String p9 = k.qx + "," + k.qy + "," + k.qz;
                String p3 = Math.round(k.qx / 1e6) + "," + Math.round(k.qy / 1e6) + "," + Math.round(k.qz / 1e6);
                q9.merge(p9, 1, Integer::sum);
                q3.merge(p3, 1, Integer::sum);
                q9Interval.merge(p9 + "#" + k.interval, 1, Integer::sum);
                q3Interval.merge(p3 + "#" + k.interval, 1, Integer::sum);
            }
            int dup9 = 0, dup3 = 0, dup9i = 0, dup3i = 0;
            for (int c : q9.values()) dup9 += c - 1;
            for (int c : q3.values()) dup3 += c - 1;
            for (int c : q9Interval.values()) dup9i += c - 1;
            for (int c : q3Interval.values()) dup3i += c - 1;
            int totalIntervals = 0;
            for (List<long[]> l : intervals.values()) totalIntervals += l.size();
            return new Diagnostics(expanded, generated, exactPos.size(), totalIntervals, dup9i, reopened, pushes, pops,
                    stalePops, dominated, dynChecks, 0, best.size(),
                    ticks.size(), q9.size(), dup9, q3.size(), dup3, intervalComputations, intervalTicks,
                    intervals.size(), devCount == 0 ? 0 : devSum / devCount, devMax, best.size(), totalIntervals);
        }
    }
}
