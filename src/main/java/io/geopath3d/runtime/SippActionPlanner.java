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
 * PHASE-26 P2-8: SIPP (safe-interval path planning) over ACTION MACROS.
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
public final class SippActionPlanner {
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

    private static final class Key {
        final Vector3 pos; final int interval;
        Key(Vector3 p, int i) { this.pos = p; this.interval = i; }
        @Override public boolean equals(Object o) {
            return o instanceof Key k && k.interval == interval && k.pos.equals(pos);
        }
        @Override public int hashCode() { return pos.hashCode() * 31 + interval; }
    }

    private static final class Node {
        final Key key; final long tick; final double g; final Node parent; final Action via; final int wait;
        Node(Key k, long t, double g, Node p, Action v, int w) {
            key = k; tick = t; this.g = g; parent = p; via = v; wait = w;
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

    public SippActionPlanner(ActionMotionChecker checker, MovementProfile profile,
                             EnvironmentSnapshot env, Config cfg) {
        this.checker = checker;
        this.profile = profile;
        this.world = new CollisionWorld(env);
        this.cfg = cfg;
    }

    public Result plan(Vector3 start, Vector3 goal, long startTick,
                       List<DynamicObstacle> obstacles, long predictionWindowEnd) {
        waitCache.clear();
        if (start == null || goal == null || obstacles == null)
            return new Result(null, -1, false, "arguments required", 0, 0, 0, 0);
        support = new SupportModel(world, world.defaultPolicy());
        if (profile.requiresGroundSupport() && !support.isSupported(profile, start))
            return new Result(null, -1, false, "start position lacks ground support", 0, 0, 0, 0);
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingDouble(
                n -> n.g + Math.ceil(n.key.pos.distance(goal) / Math.max(1e-9, cfg.maxDisplacementPerTick()))));
        Map<Key, Double> best = new HashMap<>();
        Map<Vector3, List<long[]>> intervals = new HashMap<>();
        List<long[]> startIntervals = safeIntervals(start, startTick, predictionWindowEnd, obstacles);
        intervals.put(start, startIntervals);
        int startInterval = -1;
        for (int i = 0; i < startIntervals.size(); i++)
            if (startIntervals.get(i)[0] <= startTick && startTick <= startIntervals.get(i)[1]) startInterval = i;
        if (startInterval < 0) return new Result(null, -1, false, "start unsafe at startTick", 0, 0, 0, 0);
        Node s0 = new Node(new Key(start, startInterval), startTick, 0, null, null, 0);
        open.add(s0);
        best.put(s0.key, 0.0);
        int expanded = 0, generated = 0, waitTransitions = 0, intervalCount = startIntervals.size();
        Node goalNode = null;

        while (!open.isEmpty() && expanded < cfg.maxExpansions()) {
            Node cur = open.poll();
            if (cur.g > best.getOrDefault(cur.key, Double.POSITIVE_INFINITY) + 1e-12) continue;
            expanded++;
            if (cur.key.pos.distance(goal) <= 0.35 && Math.abs(cur.key.pos.y() - goal.y()) <= 0.35) {
                goalNode = cur;
                break;
            }
            long[] curInterval = intervals.get(cur.key.pos).get(cur.key.interval);
            // WAIT inside the current safe interval: move arrival tick forward without moving
            if (cfg.maxWaitTicks() > 0 && cur.tick + 1 <= curInterval[1]) {
                long dep = Math.min(curInterval[1], cur.tick + cfg.maxWaitTicks());
                for (long t = cur.tick + cfg.departureGranularity(); t <= dep; t += cfg.departureGranularity()) {
                    int waitTicks = (int) (t - cur.tick);
                    // PHASE-27: SIPP wait is a REAL executable WAIT action at the grounded rest
                    // position (zero displacement, zero control), never an invisible time jump.
                    Action[] waits = waitCache.computeIfAbsent(
                            cur.key.pos.x() + "," + cur.key.pos.y() + "," + cur.key.pos.z(),
                            k -> io.geopath3d.action.WaitAction.buildPrefixes(
                                    profile, world, cur.key.pos, cfg.maxWaitTicks()));
                    Action waitAction = waits != null && waitTicks <= waits.length ? waits[waitTicks - 1] : null;
                    if (waitAction == null) continue;
                    waitTransitions++;
                    double ng = cur.g + waitTicks;
                    Key nk = new Key(cur.key.pos, cur.key.interval);
                    Node n = new Node(nk, t, ng, cur, waitAction, waitTicks);
                    if (ng < best.getOrDefault(nk, Double.POSITIVE_INFINITY) - 1e-12) {
                        best.put(nk, ng);
                        open.add(n);
                    }
                }
            }
            // action edges from the current rest position
            for (double dx = -1; dx <= 1; dx++)
                for (double dz = -1; dz <= 1; dz++) {
                    if (dx == 0 && dz == 0) continue;
                    for (double dy : new double[]{0, 1, -1}) {
                        Vector3 target = new Vector3(cur.key.pos.x() + dx, cur.key.pos.y() + dy,
                                cur.key.pos.z() + dz);
                        MoveCheck mc = checker.check(cur.key.pos, target);
                        generated++;
                        if (!mc.allowed() || mc.action() == null) continue;
                        Action action = mc.action();
                        if (!support.isSupported(profile, action.end())) continue;
                        List<long[]> tgtIntervals = intervals.computeIfAbsent(action.end(),
                                p -> safeIntervals(p, startTick, predictionWindowEnd, obstacles));
                        intervalCount += 0; // already counted on first creation below
                        // earliest feasible departure inside the current safe interval:
                        long earliest = cur.tick;
                        long latest = Math.min(curInterval[1], predictionWindowEnd - action.ticks());
                        long chosen = -1;
                        for (long dep = earliest; dep <= latest; dep += Math.max(1, cfg.departureGranularity())) {
                            if (dep < cur.tick) continue;
                            // wait at source from cur.tick to dep must be safe (inside the safe interval)
                            if (dep > curInterval[1]) break;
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
                                        cur.key.pos.x() + "," + cur.key.pos.y() + "," + cur.key.pos.z(),
                                        k -> io.geopath3d.action.WaitAction.buildPrefixes(
                                                profile, world, cur.key.pos, cfg.maxWaitTicks()));
                                Action waitAction = waits != null && waitTicks <= waits.length ? waits[waitTicks - 1] : null;
                                if (waitAction == null) { chosen = -1; break; }
                                Key wk = new Key(cur.key.pos, cur.key.interval);
                                baseG = cur.g + waitTicks;
                                parent = new Node(wk, dep, baseG, cur, waitAction, waitTicks);
                                Double oldW = best.get(wk);
                                if (oldW == null || baseG < oldW - 1e-12) {
                                    best.put(wk, baseG);
                                    open.add(parent);
                                }
                            }
                            double ng = baseG + action.ticks();
                            Key nk = new Key(action.end(), idx);
                            if (ng < best.getOrDefault(nk, Double.POSITIVE_INFINITY) - 1e-12) {
                                best.put(nk, ng);
                                open.add(new Node(nk, arr, ng, parent, action, 0));
                            }
                            break;
                        }
                    }
                }
        }
        if (goalNode == null)
            return new Result(null, -1, false, "no SIPP path within budget", expanded, generated,
                    intervalCount, waitTransitions);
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
                    expanded, generated, intervalCount, waitTransitions);
        Path validated = p.withValidation(vr);
        TimedPath timed = TimedPath.of(validated, startTick, goalNode.tick, DynamicRevision.current());
        return new Result(validated, goalNode.tick, true, null, expanded, generated,
                intervalCount, waitTransitions, timed);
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
                    AABB b = ob.boundsOver(t, lastTick ? t : t + 1);
                    double err = ob.maxErrorOver(t, lastTick ? t : t + 1);
                    if (!Double.isFinite(err)) { safe = false; break; }
                    if (body.intersects(inflate(b, err))) { safe = false; break; }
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
}
