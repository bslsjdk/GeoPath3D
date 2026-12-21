package io.geopath3d.trajectory;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;

import java.util.*;

/**
 * Minimal time-aware planner prototype (PHASE 6). NOT a replacement for the geometric A*.
 *
 * State = (grid cell, discretised heading 0..7). Edge cost = travel time + turn penalty:
 *   c = dist / vmax + turnWeight * |Δheading| / maxTurnRate
 * Heuristic h = euclidean(pos, goal) / vmax — admissible because turn penalty >= 0 and
 * actual speed never exceeds vmax. This is proved in docs/PHASE6-ALGORITHMS.md.
 *
 * Every edge is validated by the existing ProfileMotionChecker (CCD), and the final path is
 * re-validated by PathValidator. Unsupported or invalid results are never returned as success.
 */
public final class TimeAwarePlanner {
    private static final int HEADINGS = 8;
    private final GridSpec grid;
    private final VelocityProfile vp;
    private final double turnWeight;
    private final int maxExpansions;

    public TimeAwarePlanner(GridSpec grid, VelocityProfile vp, double turnWeight, int maxExpansions) {
        if (grid == null || vp == null || maxExpansions <= 0) throw new IllegalArgumentException("arguments required");
        this.grid = grid; this.vp = vp; this.turnWeight = turnWeight; this.maxExpansions = maxExpansions;
    }

    public static final class Result {
        private final Path path;
        private final double time;
        private final int expanded;
        private final boolean success;
        private final String reason;
        private Result(Path p, double t, int e, boolean s, String r) {
            this.path = p; this.time = t; this.expanded = e; this.success = s; this.reason = r;
        }
        public Path path() { return path; }
        public double time() { return time; }
        public int expanded() { return expanded; }
        public boolean success() { return success; }
        public String reason() { return reason; }
    }

    private record Key(int ix, int iy, int iz, int h) {}
    private static final class Entry implements Comparable<Entry> {
        final Key key; final double f; final long seq;
        Entry(Key k, double f, long seq) { this.key = k; this.f = f; this.seq = seq; }
        public int compareTo(Entry o) { int c = Double.compare(f, o.f); return c != 0 ? c : Long.compare(seq, o.seq); }
    }
    private static final class State {
        double g = Double.POSITIVE_INFINITY;
        Key parent;
        boolean closed;
    }

    public Result plan(MovementProfile profile, EnvironmentSnapshot env, Vector3 start, Vector3 goal) {
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, new ContinuousCollisionDetector(),
                profile, ContactPolicy.ALLOW_TOUCHING, 0);
        PathValidator validator = new PathValidator(world, new ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING);

        Key startKey = keyOf(grid, start, 0);
        Map<Key, State> states = new HashMap<>();
        PriorityQueue<Entry> open = new PriorityQueue<>();
        long seq = 0;
        State ss = new State(); ss.g = 0; states.put(startKey, ss);
        open.add(new Entry(startKey, h(start, goal), seq++));

        int expanded = 0;
        Key bestGoal = null;
        double bestGoalTime = Double.POSITIVE_INFINITY;
        int[] dx = {1,1,0,-1,-1,-1,0,1};
        int[] dz = {0,1,1,1,0,-1,-1,-1};

        while (!open.isEmpty() && expanded < maxExpansions) {
            // Optimal stopping: h is an admissible lower bound on the remaining direct goal
            // edge (dist/vmax, turn penalty >= 0). Once the minimum f in OPEN reaches the best
            // complete goal time, no later node can improve it.
            if (bestGoal != null && !open.isEmpty() && open.peek().f >= bestGoalTime - 1e-12) break;
            Entry e = open.poll();
            State st = states.get(e.key);
            if (st == null || st.closed || e.f > st.g + h(posOf(e.key), goal) + 1e-12) continue;
            st.closed = true; expanded++;
            Vector3 cur = posOf(e.key);
            double curH = start.distance(goal) < 1e-12 ? 0 : e.key.h() * (2 * Math.PI / HEADINGS);

            // goal connection: if current can move straight to goal
            io.geopath3d.validation.MoveCheck mc = checker.check(cur, goal);
            if (mc.allowed()) {
                double dt = cur.distance(goal) / vp.maxSpeed();
                // Bug fix (phase-7): the final goal segment also has a turn from the current
                // heading to the goal direction. Omitting it made bestGoalTime inconsistent with
                // the edge cost formula and under-reported J* (phase-7 audit found ~0.56s gap).
                double goalHeading = Math.atan2(goal.z() - cur.z(), goal.x() - cur.x());
                double dThetaGoal = Math.abs(normalizeAngle(goalHeading - curH));
                double turnGoal = turnWeight * dThetaGoal / vp.maxTurnRate();
                double total = st.g + dt + turnGoal;
                if (total < bestGoalTime) { bestGoalTime = total; bestGoal = e.key; }
            }
            // expand 8 horizontal neighbours at the same cell height
            for (int dir = 0; dir < HEADINGS; dir++) {
                int nx = e.key.ix() + dx[dir], nz = e.key.iz() + dz[dir];
                Vector3 np = grid.toWorld(nx, e.key.iy(), nz);
                io.geopath3d.validation.MoveCheck m = checker.check(cur, np);
                if (!m.allowed()) continue;
                double travel = cur.distance(np) / vp.maxSpeed();
                double dTheta = Math.abs(normalizeAngle(dir * (2 * Math.PI / HEADINGS) - curH));
                double turn = turnWeight * dTheta / vp.maxTurnRate();
                double ng = st.g + travel + turn;
                Key nk = new Key(nx, e.key.iy(), nz, dir);
                State ns = states.computeIfAbsent(nk, k -> new State());
                if (ng < ns.g - 1e-12) {
                    ns.g = ng; ns.parent = e.key; ns.closed = false;
                    open.add(new Entry(nk, ng + h(np, goal), seq++));
                }
            }
        }

        if (bestGoal == null) return new Result(null, 0, expanded, false, "no path within expansion budget");
        // reconstruct
        List<Vector3> wp = new ArrayList<>();
        Key c = bestGoal;
        while (c != null) { wp.add(posOf(c)); c = states.get(c).parent; }
        Collections.reverse(wp);
        wp.add(goal);
        Path raw = Path.of(wp, profile, env.revision());
        if (!validator.validate(raw, true).valid()) {
            return new Result(null, 0, expanded, false, "generated path failed validation");
        }
        return new Result(raw.withValidation(validator.validate(raw, true)), bestGoalTime, expanded, true, null);
    }

    private double h(Vector3 p, Vector3 goal) { return p.distance(goal) / vp.maxSpeed(); }

    private static Key keyOf(GridSpec g, Vector3 p, int h) {
        int[] c = g.toCell(p);
        return new Key(c[0], c[1], c[2], h);
    }
    private Vector3 posOf(Key k) { return grid.toWorld(k.ix(), k.iy(), k.iz()); }
    private static double normalizeAngle(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
