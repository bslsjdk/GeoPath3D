package io.geopath3d.planning;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.validation.MotionChecker;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;
import io.geopath3d.validation.ValidationResult;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

/**
 * Grid-based planner supporting Dijkstra, A*, Theta* and Lazy Theta*. The search runs on a
 * 26-neighbor reference-point grid, but every edge (and every any-angle shortcut) is validated
 * by sweeping the real agent shape with continuous collision detection. Start and goal are
 * virtual nodes connected to nearby grid cells whose connecting segments are validated.
 */
public final class GridSearchPlanner {
    private final SearchAlgorithm algorithm;
    private final GridSpec grid;
    private final boolean useOctile;
    /** PHASE-22: per-tick displacement upper bound for action-mode tick heuristic (0 = unused). */
    private double actionMaxPerTick;

    public GridSearchPlanner(SearchAlgorithm algorithm, GridSpec grid, boolean useOctile) {
        if (algorithm == null || grid == null) throw new IllegalArgumentException("algorithm and grid required");
        this.algorithm = algorithm;
        this.grid = grid;
        this.useOctile = useOctile;
    }

    private static final class Node {
        // PHASE-22: an action-model node's position is the real terminal state of the action
        // that currently achieves its best g; it is updated together with g/parent.
        Vector3 pos;
        final int[] cell; // null for virtual nodes
        double g = Double.POSITIVE_INFINITY;
        Node parent;
        io.geopath3d.action.Action parentAction;
        boolean closed;
        boolean virtual;
        long seq;

        Node(Vector3 pos, int[] cell) { this.pos = pos; this.cell = cell; }

        String key() {
            return cell == null ? "V" + pos.x() + "," + pos.y() + "," + pos.z() : cell[0] + "," + cell[1] + "," + cell[2];
        }
    }

    /**
     * Immutable priority-queue entry. Captures f/g/seq at push time; Node.g/seq may later change,
     * but this entry never does, so PriorityQueue's heap invariant is preserved. A popped entry
     * is stale iff its captured g/seq no longer matches the node's current values.
     */
    private static final class OpenEntry {
        final Node node;
        final double f;
        final double g;
        final long seq;

        OpenEntry(Node node, double f, double g, long seq) {
            this.node = node; this.f = f; this.g = g; this.seq = seq;
        }
        boolean isStale() { return node.g != g || node.seq != seq; }
    }

    public PathResult plan(SearchContext ctx, Vector3 start, Vector3 goal, PathValidator validator) {
        long t0 = System.nanoTime();
        SearchStatistics stats = ctx.stats();
        EnvironmentSnapshot env = ctx.snapshot();
        MovementProfile profile = ctx.profile();
        long revision = env.revision();
        // cancellation / budget takes precedence over start/goal classification
        if (ctx.checkStop()) {
            ctx.finish();
            return PathResult.failure(ctx.cancelled() ? PathStatus.CANCELLED : PathStatus.BUDGET_EXCEEDED,
                    null, stats, revision, List.of(ctx.cancelled() ? "cancelled" : "budget exceeded: " + ctx.budgetReason()));
        }
        // start / goal validity
        MoveCheck startCheck = ctx.checkMove(start, start);
        if (!startCheck.allowed()) {
            ctx.finish();
            return PathResult.failure(PathStatus.START_BLOCKED, null, stats, revision, List.of(startCheck.reason()));
        }
        MoveCheck goalCheck = ctx.checkMove(goal, goal);
        if (!goalCheck.allowed()) {
            ctx.finish();
            return PathResult.failure(PathStatus.GOAL_BLOCKED, null, stats, revision, List.of(goalCheck.reason()));
        }
        if (start.distanceSquared(goal) == 0.0) {
            Path p = Path.of(List.of(start), profile, revision);
            ValidationResult vr = validator.validate(p);
            ctx.finish();
            if (!vr.valid()) return PathResult.failure(PathStatus.NO_PATH, p, stats, revision, vr.failures());
            return PathResult.success(p.withValidation(vr), stats, revision, List.of("zero-length path"));
        }
        boolean actionModel = ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker;
        // PHASE-22: action-mode edge cost is ticks, so the heuristic must be a tick lower bound.
        // maxActionDisplacementPerTick is a proven upper bound on the distance a body can move
        // in one tick for this profile/snapshot; h = distance / bound is admissible/consistent.
        this.actionMaxPerTick = actionModel ? maxDisplacementPerTick(profile, env) : 0.0;
        // Direct path first (only when algorithm is AUTO; explicit algorithms still try direct as fast path? spec: DirectPath优先)
        MoveCheck direct = ctx.checkMove(start, goal);
        if (direct.allowed()) {
            Path p = directActionPath(ctx, profile, start, goal, revision, actionModel);
            if (p != null) {
                ValidationResult vr = validator.validate(p);
                if (vr.valid()) {
                    if (ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker m) stats.addActionStats(m.stats());
                    ctx.finish();
                    return PathResult.success(p.withValidation(vr), stats, revision, List.of("direct path"));
                }
            }
        }
        if (algorithm == SearchAlgorithm.DIRECT) {
            ctx.finish();
            return PathResult.failure(PathStatus.NO_PATH, null, stats, revision, List.of("direct path not feasible"));
        }

        // PHASE-22: action-model edges always end at the action's real terminal state; any-angle
        // shortcuts use straight-line costs and are not valid for action edges.
        boolean anyAngle = !actionModel && (algorithm == SearchAlgorithm.THETA_STAR || algorithm == SearchAlgorithm.LAZY_THETA_STAR);
        boolean lazy = !actionModel && algorithm == SearchAlgorithm.LAZY_THETA_STAR;
        boolean useH = algorithm != SearchAlgorithm.DIJKSTRA;

        long searchStartNanos = System.nanoTime();
        Map<String, Node> nodes = new HashMap<>();
        Node startNode = new Node(start, null);
        startNode.virtual = true;
        startNode.g = 0.0;
        nodes.put(startNode.key(), startNode);

        // virtual start -> nearby grid cells (validated)
        List<Node> initial = new ArrayList<>();
        GridNeighborGenerator gen = new GridNeighborGenerator(grid);
        for (Vector3 gp : gen.nearbyGridPoints(start, 1)) {
            if (ctx.checkStop()) return abort(ctx, stats, revision, t0, null, start, goal, profile, validator);
            MoveCheck mc = ctx.checkMove(start, gp);
            if (!mc.allowed()) continue;
            io.geopath3d.action.Action act = actionModel ? actionFor(ctx, start, gp) : null;
            if (actionModel && act == null) continue;
            // PHASE-22: the search node of an action edge is the action's real terminal state.
            Vector3 nodePos = actionModel ? act.end() : gp;
            int[] cell = grid.toCell(nodePos);
            String key = keyOf(cell);
            Node n = nodes.computeIfAbsent(key, k -> new Node(nodePos, cell));
            if (mc.cost() < n.g) {
                n.g = mc.cost();
                n.parent = startNode;
                n.parentAction = act != null ? act : actionFor(ctx, start, gp);
                initial.add(n);
            }
        }
        // virtual goal connections are evaluated when a node is expanded (on-the-fly)
        if (initial.isEmpty()) {
            ctx.finish();
            return PathResult.failure(PathStatus.NO_PATH, null, stats, revision, List.of("no reachable grid cell near start"));
        }

        PriorityQueue<OpenEntry> open = new PriorityQueue<>((a, b) -> {
            int c = Double.compare(a.f, b.f);
            return c != 0 ? c : Long.compare(a.seq, b.seq);
        });
        long seq = 0;
        for (Node n : initial) { n.seq = seq++; open.add(new OpenEntry(n, n.g + h(n, goal), n.g, n.seq)); ctx.tryDiscover(); }
        Map<Node, Boolean> inOpen = new HashMap<>();
        for (Node n : initial) inOpen.put(n, true);
        int expanded = 0;
        Node bestGoal = null;
        io.geopath3d.action.Action goalAction = null;
        double bestGoalCost = Double.POSITIVE_INFINITY;
        boolean goalClosed = false;
        boolean aborted = false;
        String abortReason = null;

        while (!open.isEmpty()) {
            if (!ctx.observeFrontier(open.size())) { aborted = true; break; }
            if (ctx.checkStop()) { aborted = true; break; }
            // Optimal stopping: h is a lower bound on the remaining direct goal edge cost
            // (the edge is a straight line of Euclidean length). Once the smallest f in OPEN
            // reaches bestGoalCost, no later node can improve the path.
            if (bestGoal != null && !open.isEmpty()) {
                OpenEntry peek = open.peek();
                double fMin = peek.f;
                if (fMin >= bestGoalCost - 1e-12) break;
            }
            OpenEntry entry = open.poll();
            if (entry.isStale()) continue; // stale entry: a newer g/seq exists for this node
            Node current = entry.node;
            inOpen.remove(current);
            if (current.closed) continue;
            // Lazy Theta*: verify parent -> current before expanding
            if (anyAngle && lazy && current.parent != null && current.parent != startNode) {
                stats.incLosChecks();
                MoveCheck lc = ctx.checkMove(current.parent.pos, current.pos);
                if (!lc.allowed()) {
                    // find best visible closed neighbor
                    Node bestParent = null;
                    double bestCost = Double.POSITIVE_INFINITY;
                    for (Node cand : closedNeighbors(nodes, current, grid)) {
                        stats.incLosChecks();
                        MoveCheck vc = ctx.checkMove(cand.pos, current.pos);
                        if (vc.allowed() && cand.g + vc.cost() < bestCost) {
                            bestCost = cand.g + vc.cost();
                            bestParent = cand;
                        }
                    }
                    if (bestParent == null) {
                        // invariant broken: no valid fallback parent; drop node
                        continue;
                    }
                    current.parent = bestParent;
                    current.g = bestCost;
                }
            }
            if (!ctx.tryExpand()) { aborted = true; break; }
            current.closed = true;
            expanded++;
            stats.incExpanded();

            // goal connection test
            if (!current.virtual) {
                stats.incLosChecks();
                MoveCheck toGoal = ctx.checkMove(current.pos, goal);
                if (toGoal.allowed()) {
                    double total = current.g + toGoal.cost();
                    if (total < bestGoalCost) {
                        bestGoalCost = total;
                        bestGoal = current;
                        goalAction = toGoal.action() != null ? toGoal.action() : actionFor(ctx, current.pos, goal);
                    }
                    // Do NOT stop on first goal connection: the direct goal-edge cost varies,
                    // so the first connection is not necessarily optimal. The loop below stops
                    // once no remaining node can beat bestGoalCost.
                    goalClosed = true;
                }
            }


            // expand grid neighbors
            int[] cell = current.cell;
            if (cell == null) continue;
            List<Node> neighbors = new ArrayList<>();
            int hReach = actionModel ? 2 : 1;
            int vReach = actionModel ? 3 : 1;
            for (int dx = -hReach; dx <= hReach; dx++) for (int dy = -vReach; dy <= vReach; dy++) for (int dz = -hReach; dz <= hReach; dz++) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                if (actionModel && dx * dx + dz * dz > hReach * hReach) continue;
                int nx = cell[0] + dx, ny = cell[1] + dy, nz = cell[2] + dz;
                if (!grid.inBounds(nx, ny, nz)) continue;
                int[] nc = {nx, ny, nz};
                Vector3 nw = grid.toWorld(nx, ny, nz);
                if (actionModel) {
                    // candidates are grid targets; the node is created from the real action end
                    neighbors.add(new Node(nw, nc));
                } else {
                    Node n = nodes.computeIfAbsent(keyOf(nc), k -> new Node(nw, nc));
                    neighbors.add(n);
                }
            }
            for (Node neighbor : neighbors) {
                if (neighbor.closed) continue;
                if (ctx.checkStop()) { aborted = true; break; }
                stats.incGeneratedEdges();
                // edge validity: base grid edge must be legal (fallback for any-angle)
                MoveCheck edge = ctx.checkMove(current.pos, neighbor.pos);
                if (!edge.allowed()) continue;
                if (actionModel) {
                    io.geopath3d.action.Action act = edge.action() != null ? edge.action() : actionFor(ctx, current.pos, neighbor.pos);
                    if (act == null) continue;
                    // PHASE-22: node position/identity = real action terminal state; actions that
                    // land within tolerance of the grid target are still the real edges.
                    Vector3 end = act.end();
                    int[] endCell = grid.toCell(end);
                    // PHASE-22: the node's position is the action's real terminal position; the
                    // cell is only the bounded search key (the same real position always
                    // regenerates the same deterministic action chain on reconstruction).
                    String ekey = keyOf(endCell);
                    Node node = nodes.computeIfAbsent(ekey, k -> new Node(end, endCell));
                    if (node.closed) continue;
                    double gCand = current.g + edge.cost();
                    if (gCand < node.g) {
                        if (!inOpen.containsKey(node) && node.g == Double.POSITIVE_INFINITY) {
                            if (!ctx.tryDiscover()) { aborted = true; break; }
                        }
                        node.g = gCand;
                        node.pos = end;
                        node.parent = current;
                        node.parentAction = act;
                        node.closed = false;
                        node.seq = seq++;
                        open.add(new OpenEntry(node, gCand + h(node, goal), gCand, node.seq));
                        inOpen.put(node, true);
                        if (!ctx.observeFrontier(open.size())) { aborted = true; break; }
                    }
                    continue;
                }
                double gCandidate;
                Node parentCandidate = current;
                io.geopath3d.action.Action edgeAction = actionFor(ctx, current.pos, neighbor.pos);
                if (!actionModel && anyAngle && current.parent != null && current.parent != startNode) {
                    if (!lazy) {
                        stats.incLosChecks();
                        MoveCheck shortcut = ctx.checkMove(current.parent.pos, neighbor.pos);
                        if (shortcut.allowed() && current.parent.g + shortcut.cost() < current.g + edge.cost()) {
                            gCandidate = current.parent.g + shortcut.cost();
                            parentCandidate = current.parent;
                            edgeAction = actionFor(ctx, current.parent.pos, neighbor.pos);
                        } else {
                            gCandidate = current.g + edge.cost();
                        }
                    } else {
                        // lazy: tentatively set parent to current.parent without LOS; fallback edge ensures base graph connectivity
                        gCandidate = current.parent.g + current.parent.pos.distance(neighbor.pos);
                        parentCandidate = current.parent;
                        if (gCandidate >= current.g + edge.cost()) {
                            gCandidate = current.g + edge.cost();
                            parentCandidate = current;
                        }
                    }
                } else {
                    gCandidate = current.g + edge.cost();
                }
                if (gCandidate < neighbor.g) {
                    if (!inOpen.containsKey(neighbor) && neighbor.g == Double.POSITIVE_INFINITY) {
                        if (!ctx.tryDiscover()) { aborted = true; break; }
                    }
                    neighbor.g = gCandidate;
                    neighbor.parent = parentCandidate;
                    if (parentCandidate == current) neighbor.parentAction = edgeAction;
                    neighbor.closed = false;
                    neighbor.seq = seq++;
                    open.add(new OpenEntry(neighbor, gCandidate + h(neighbor, goal), gCandidate, neighbor.seq));
                    inOpen.put(neighbor, true);
                    if (!ctx.observeFrontier(open.size())) { aborted = true; break; }
                }
            }
            if (aborted) break;
        }
        stats.addSearchNanos(System.nanoTime() - searchStartNanos);
        stats.setNodeCount(nodes.size());
        if (aborted) return abort(ctx, stats, revision, t0, bestGoal, start, goal, profile, validator);
        if (bestGoal == null) {
            ctx.finish();
            return PathResult.failure(PathStatus.NO_PATH, null, stats, revision,
                    List.of("no path within search bounds (expanded=" + expanded + ")"));
        }
        // reconstruct via the shared helper (same validation path as abort's PARTIAL)
        io.geopath3d.action.ActionMotionChecker amc = ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker m ? m : null;
        long reconstructStartNanos = System.nanoTime();
        PathResult done = reconstruct(bestGoal, start, goal, profile, validator, stats, revision, true, goalAction, amc);
        stats.addReconstructNanos(System.nanoTime() - reconstructStartNanos);
        if (amc != null) stats.addActionStats(amc.stats());
        ctx.finish();
        if (done == null) {
            return PathResult.failure(PathStatus.INTERNAL_ERROR, null, stats, revision,
                    List.of("planned path failed validation"));
        }
        return done;
    }

    private static List<Node> closedNeighbors(Map<String, Node> nodes, Node current, GridSpec grid) {
        List<Node> out = new ArrayList<>();
        if (current.cell == null) return out;
        int[] cell = current.cell;
        for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) {
            if (dx == 0 && dy == 0 && dz == 0) continue;
            Node n = nodes.get((cell[0] + dx) + "," + (cell[1] + dy) + "," + (cell[2] + dz));
            if (n != null && n.closed) out.add(n);
        }
        return out;
    }

    private double h(Node n, Vector3 goal) {
        if (algorithm == SearchAlgorithm.DIJKSTRA) return 0.0;
        if (actionMaxPerTick > 0) {
            // PHASE-22: edge cost is tick count; the Euclidean distance is NOT a tick lower
            // bound (a tick can move up to actionMaxPerTick). distance/bound is admissible and
            // consistent with the per-tick movement bound proven in maxDisplacementPerTick.
            return Heuristics.euclidean(n.pos, goal) / actionMaxPerTick;
        }
        // Euclidean is both admissible/consistent AND an exact lower bound on the direct
        // goal-edge cost used by the optimal stopping rule (fMin >= bestGoalCost). Octile is
        // >= Euclidean and therefore overestimates that edge: phase-3 found 4/120 cases where
        // A* stopped early and returned a longer path than Dijkstra. Keep useOctile accepted
        // for API compatibility but do not use it here; see docs/PHASE3-DATASSTRUCTURES.md.
        return Heuristics.euclidean(n.pos, goal);
    }

    /**
     * PHASE-22: proven upper bound on the distance the body can move in one tick under the
     * action model for this profile and snapshot.
     *  - vertical: max(jumpVelocity * maxJumpMultiplier, gravity*verticalDrag/(1-verticalDrag))
     *    (a jump impulse tick or the terminal falling speed);
     *  - horizontal: steady ground speed v = inputVel/(1-f) with the lowest slipperiness and
     *    highest velocity multiplier present in the snapshot's surface map, plus the sprint jump
     *    boost (a one-tick impulse), and the air input speed as a floor.
     *  - the moved distance is sqrt(horizontal^2 + vertical^2), so the sum of the two bounds is
     *    a safe bound (>= sqrt). Unknown/empty surface maps fall back to the motion parameters'
     *    own slipperiness and multiplier 1.
     */
    private static double maxDisplacementPerTick(MovementProfile profile, EnvironmentSnapshot env) {
        io.geopath3d.action.MotionParameters p = profile.motion();
        if (p == null) return 0.0;
        double minSlip = p.groundSlipperiness(), maxVelMult = p.velocityMultiplier(), maxJumpMult = 1.0;
        boolean any = false;
        for (io.geopath3d.environment.SurfaceProperties sp : env.surfacePropertyMap().values()) {
            if (!sp.known()) continue;
            if (!any) { minSlip = sp.slipperiness(); maxVelMult = sp.velocityMultiplier(); maxJumpMult = sp.jumpVelocityMultiplier(); any = true; }
            else {
                minSlip = Math.min(minSlip, sp.slipperiness());
                maxVelMult = Math.max(maxVelMult, sp.velocityMultiplier());
                maxJumpMult = Math.max(maxJumpMult, sp.jumpVelocityMultiplier());
            }
        }
        double inputVel = p.groundSpeed() * p.groundSpeedFactor() / (minSlip * minSlip * minSlip) * p.inputScale();
        double f = Math.min(0.999, minSlip * p.horizontalDrag());
        double steady = inputVel / (1.0 - f);
        double air = p.airSpeed() * p.inputScale() / (1.0 - p.horizontalDrag());
        double horiz = Math.max(steady, air) * maxVelMult + p.sprintJumpBoost() + inputVel;
        double terminalFall = p.verticalDrag() < 1.0
                ? p.gravity() * p.verticalDrag() / (1.0 - p.verticalDrag()) : p.gravity() * 1000.0;
        double vert = Math.max(p.jumpVelocity() * maxJumpMult, terminalFall) * maxVelMult;
        return horiz + vert;
    }

    private static String keyOf(int[] c) { return c[0] + "," + c[1] + "," + c[2]; }

    /**
     * Handles budget exhaustion / cancellation. Phase-8 fix: if a complete goal candidate was
     * already found, reconstruct and independently validate it; only a VALID path may be returned
     * (as PARTIAL). Never discard a validated first solution just because the search was cut short.
     */
    private PathResult abort(SearchContext ctx, SearchStatistics stats, long revision, long t0, Node bestGoal,
                             Vector3 start, Vector3 goal, MovementProfile profile, PathValidator validator) {
        ctx.finish();
        String reason = ctx.cancelled() ? "cancelled" : "budget exceeded: " + ctx.budgetReason();
        PathStatus status = ctx.cancelled() ? PathStatus.CANCELLED : PathStatus.BUDGET_EXCEEDED;
        if (bestGoal != null) {
            io.geopath3d.action.ActionMotionChecker amc = ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker m ? m : null;
            PathResult rebuilt = reconstruct(bestGoal, start, goal, profile, validator, stats, revision, false, null, amc);
            if (rebuilt != null && rebuilt.solutionValidated()) {
                // Upgrade to PARTIAL: path is complete+validated but optimality unproven.
                return PathResult.partial(rebuilt.path(), stats, revision, reason,
                        List.of(reason + "; path validated but optimality not proven"));
            }
        }
        return PathResult.failure(status, null, stats, revision, List.of(reason));
    }

    /**
     * Reconstructs the path ending at bestGoal and validates it. Returns null on failure.
     * @param complete true for normal completion (SUCCESS), false for partial (optimality unproven).
     */
    private PathResult reconstruct(Node bestGoal, Vector3 start, Vector3 goal, MovementProfile profile,
                                   PathValidator validator, SearchStatistics stats, long revision, boolean complete,
                                   io.geopath3d.action.Action goalAction, io.geopath3d.action.ActionMotionChecker amc) {
        List<Vector3> pts = new ArrayList<>();
        pts.add(goal);
        Node c = bestGoal;
        while (c != null) { pts.add(c.pos); c = c.parent; }
        Collections.reverse(pts);
        List<Vector3> clean = new ArrayList<>();
        for (Vector3 p : pts) if (clean.isEmpty() || !clean.get(clean.size() - 1).equals(p)) clean.add(p);
        if (clean.isEmpty() || !clean.get(0).equals(start)) clean.add(0, start);
        if (!clean.get(clean.size() - 1).equals(goal)) clean.add(goal);
        boolean actionModel = profile.motion() != null;
        Path raw;
        if (actionModel) {
            // PHASE-21: rebuild the chain by generating a real macro action for every edge,
            // starting from the previous action's actual end so the segments chain exactly.
            // PHASE-22: rebuild the chain from the exact actions the search used (node.parentAction),
            // not by regenerating from node positions: a regenerated action toward its own end
            // would brake differently and no longer be the edge the search graph contained.
            List<io.geopath3d.action.Action> chain = new ArrayList<>();
            Node cur = bestGoal;
            while (cur != null && cur.parent != null) {
                io.geopath3d.action.Action act = cur.parentAction;
                if (act == null) return null;
                chain.add(act);
                cur = cur.parent;
            }
            Collections.reverse(chain);
            if (amc == null) return null;
            List<Vector3> wps = new ArrayList<>();
            List<PathSegment> segs = new ArrayList<>();
            Vector3 here = start;
            wps.add(start);
            for (io.geopath3d.action.Action act : chain) {
                if (!act.start().equals(here)) return null;
                segs.add(PathSegment.ofAction(act));
                wps.add(act.end());
                here = act.end();
            }
            if (!here.equals(goal)) {
                io.geopath3d.action.Action act = goalAction != null && goalAction.start().equals(here)
                        ? goalAction : amc.checkAction(here, goal);
                if (act == null) return null;
                // the final goal edge may end within the generator's arrival tolerance
                segs.add(PathSegment.ofAction(act));
                wps.add(act.end());
            }
            if (segs.isEmpty()) return null;
            raw = Path.ofWithSegments(wps, segs, profile, revision);
        } else {
            raw = Path.of(clean, profile, revision);
        }
        ValidationResult vr = validator.validate(raw);
        if (!vr.valid()) return null;
        Path valid = raw.withValidation(vr);
        return complete
                ? PathResult.success(valid, stats, revision, List.of("search completed"))
                : PathResult.partial(valid, stats, revision, "interrupted", List.of("path validated"));
    }

    private static Path directActionPath(SearchContext ctx, MovementProfile profile, Vector3 start,
                                         Vector3 goal, long revision, boolean actionModel) {
        if (!actionModel) return Path.of(List.of(start, goal), profile, revision);
        if (!(ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker amc)) return null;
        io.geopath3d.action.Action act = amc.checkAction(start, goal);
        if (act == null) return null;
        return Path.ofWithSegments(List.of(start, act.end()), List.of(PathSegment.ofAction(act)), profile, revision);
    }

    private static io.geopath3d.action.Action actionFor(SearchContext ctx, Vector3 from, Vector3 to) {
        if (ctx.checker() instanceof io.geopath3d.action.ActionMotionChecker amc) {
            return amc.checkAction(from, to);
        }
        return null;
    }
}
