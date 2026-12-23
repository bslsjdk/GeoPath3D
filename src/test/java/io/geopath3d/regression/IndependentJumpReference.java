package io.geopath3d.regression;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Quaternion;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * PHASE-21: independent reference implementation of the vanilla 1.21.1 discrete movement for a
 * single player-sized box. It shares NO code with {@code JumpDynamics}: collision clipping,
 * auto-step, input rotation and friction are re-implemented here from the observed formulas so
 * the production dynamics can be differentially compared against a second implementation.
 *
 * Reference inputs are deliberately plain numbers (the same parameter set) and an immutable
 * snapshot; it never touches {@code io.geopath3d.action}.
 */
final class IndependentJumpReference {
    static final class Params {
        double gravity = 0.08, verticalDrag = 0.9800000190734863, horizontalDrag = 0.91;
        double slipperiness = 0.6, groundSpeed = 0.1, groundSpeedFactor = 0.21600002;
        double airSpeed = 0.02, jumpVelocity = 0.42, stepHeight = 0.6, zeroThreshold = 0.003;
        double inputScale = 0.98;
    }

    static final class State {
        double x, y, z, vx, vy, vz;
        boolean onGround;
        float yaw;
        boolean sprint;
        State copy() {
            State s = new State();
            s.x = x; s.y = y; s.z = z; s.vx = vx; s.vy = vy; s.vz = vz;
            s.onGround = onGround; s.yaw = yaw; s.sprint = sprint;
            return s;
        }
    }

    /** Outcome of one reference step. */
    static final class RefError extends RuntimeException {
        RefError(String message) { super(message); }
    }

    private final Params p;
    private final List<AABB> boxes;

    IndependentJumpReference(Params p, EnvironmentSnapshot snapshot) {
        this.p = p;
        this.boxes = new ArrayList<>();
        for (CollisionObject o : snapshot.objects()) collect(o.shape(), o.transform());
    }

    private void collect(Shape3D shape, Transform3D t) {
        if (shape instanceof CompoundShape c) {
            for (Shape3D child : c.children()) collect(child, t);
            return;
        }
        if (!(shape instanceof BoxShape b)) throw new RefError("unsupported shape " + shape.getClass().getSimpleName());
        Quaternion q = t.rotation();
        if (!(q.approxEquals(Quaternion.IDENTITY, NumericTolerance.DEFAULT) || Math.abs(q.w()) >= 1.0 - 1e-9))
            throw new RefError("rotated collision transform unsupported by reference");
        AABB w = b.box().translate(t.translation());
        if (w.sizeX() > 0 && w.sizeY() > 0 && w.sizeZ() > 0) boxes.add(w);
    }

    State step(State s, double forward, double sideways, boolean jumping) {
        State n = s.copy();
        // 1. zero clamp
        if (Math.abs(n.vx) < p.zeroThreshold) n.vx = 0;
        if (Math.abs(n.vy) < p.zeroThreshold) n.vy = 0;
        if (Math.abs(n.vz) < p.zeroThreshold) n.vz = 0;

        // 2. jump
        if (jumping && n.onGround) {
            n.vy = p.jumpVelocity;
            if (n.sprint) {
                double rad = Math.toRadians(n.yaw);
                n.vx += -Math.sin(rad) * 0.2;
                n.vz += Math.cos(rad) * 0.2;
            }
        }

        // 3. friction and input
        double f = n.onGround ? p.slipperiness * p.horizontalDrag : p.horizontalDrag;
        double speed;
        if (n.onGround) speed = p.groundSpeed * p.groundSpeedFactor / (p.slipperiness * p.slipperiness * p.slipperiness);
        else speed = 0.02;
        double fw = forward * p.inputScale, sw = sideways * p.inputScale;
        double len2 = fw * fw + sw * sw;
        if (len2 >= 1e-7) {
            if (len2 > 1.0) { double l = Math.sqrt(len2); fw /= l; sw /= l; }
            fw *= speed; sw *= speed;
            float rad = (float) Math.toRadians(n.yaw);
            float sin = (float) Math.sin(rad), cos = (float) Math.cos(rad);
            n.vx += (double) (sw * cos - fw * sin);
            n.vz += (double) (fw * cos + sw * sin);
        }

        // 4. move
        AABB box = AABB.of(n.x - 0.3, n.y, n.z - 0.3, n.x + 0.3, n.y + 1.8, n.z + 0.3);
        double dx = n.vx, dy = n.vy, dz = n.vz;
        // collect candidates covering the swept + step region
        AABB region = box.stretch(dx, dy, dz).stretch(0, p.stepHeight, 0);
        List<AABB> cand = new ArrayList<>();
        for (AABB b : boxes) if (overlaps(region, b)) cand.add(b);
        double[] adj = resolve(new double[]{dx, dy, dz}, box, cand);
        double ax = adj[0], ay = adj[1], az = adj[2];
        boolean hitX = Math.abs(dx - ax) > 1e-7;
        boolean hitZ = Math.abs(dz - az) > 1e-7;
        boolean vertical = Math.abs(dy - ay) > 1e-7;
        boolean groundCollision = vertical && dy < 0;
        boolean steppedUp = false;
        if (p.stepHeight > 0 && (groundCollision || n.onGround) && (hitX || hitZ)) {
            AABB box2 = groundCollision ? box.translate(0, ay, 0) : box;
            AABB stretch = box2.stretch(dx, p.stepHeight, dz);
            if (!groundCollision) stretch = stretch.stretch(0, -9.999999747378752E-6, 0);
            List<AABB> stepCand = new ArrayList<>();
            for (AABB b : cand) if (overlaps(stretch, b)) stepCand.add(b);
            List<Double> heights = new ArrayList<>();
            for (AABB b : stepCand) {
                for (double y : new double[]{b.minY(), b.maxY()}) {
                    double h = y - box2.minY();
                    if (h <= 0 || (float) h == (float) ay || h > p.stepHeight) continue;
                    boolean dup = false;
                    for (double e : heights) if (Math.abs(e - h) < 1e-9) { dup = true; break; }
                    if (!dup) heights.add(h);
                }
            }
            heights.sort(Comparator.naturalOrder());
            for (double h : heights) {
                double[] a2 = resolve(new double[]{dx, h, dz}, box2, stepCand);
                if (a2[0] * a2[0] + a2[2] * a2[2] > ax * ax + az * az) {
                    ax = a2[0]; ay = a2[1] - (box.minY() - box2.minY()); az = a2[2];
                    steppedUp = true;
                    break;
                }
            }
        }
        // vanilla recomputes horizontal/vertical collision from the ORIGINAL delta vs the
        // final (possibly stepped-up) adjusted delta
        hitX = Math.abs(dx - ax) > 1e-7;
        hitZ = Math.abs(dz - az) > 1e-7;
        vertical = Math.abs(dy - ay) > 1e-7;
        groundCollision = vertical && dy < 0;
        n.x += ax; n.y += ay; n.z += az;
        n.onGround = groundCollision;
        if (hitX) n.vx = 0;
        if (hitZ) n.vz = 0;
        // independent copy of Block.onEntityLand: a downward vertical collision zeroes vy
        if (groundCollision) n.vy = 0;

        // 5. gravity + drag
        n.vy = (n.vy - p.gravity) * p.verticalDrag;
        n.vx *= f;
        n.vz *= f;
        return n;
    }

    /** Independent axis clipping: Y, then larger horizontal axis, then the other. */
    private double[] resolve(double[] d, AABB box, List<AABB> cand) {
        double dx = d[0], dy = d[1], dz = d[2];
        AABB cur = box;
        if (dy != 0) { dy = clip(cur, cand, 1, dy); if (dy != 0) cur = cur.translate(0, dy, 0); }
        boolean swap = Math.abs(dx) < Math.abs(dz);
        if (swap && dz != 0) { dz = clip(cur, cand, 2, dz); if (dz != 0) cur = cur.translate(0, 0, dz); }
        if (dx != 0) { dx = clip(cur, cand, 0, dx); if (!swap && dx != 0) cur = cur.translate(dx, 0, 0); }
        if (!swap && dz != 0) { dz = clip(cur, cand, 2, dz); }
        return new double[]{dx, dy, dz};
    }

    private static final double E = 1e-7;

    private double clip(AABB box, List<AABB> cand, int axis, double d) {
        if (Math.abs(d) < E) return 0;
        double[] lo = {box.minX(), box.minY(), box.minZ()};
        double[] hi = {box.maxX(), box.maxY(), box.maxZ()};
        double result = d;
        for (AABB b : cand) {
            double[] blo = {b.minX(), b.minY(), b.minZ()};
            double[] bhi = {b.maxX(), b.maxY(), b.maxZ()};
            int[] other = axis == 0 ? new int[]{1, 2} : axis == 1 ? new int[]{0, 2} : new int[]{0, 1};
            if (!(hi[other[0]] > blo[other[0]] + E && lo[other[0]] < bhi[other[0]] - E)) continue;
            if (!(hi[other[1]] > blo[other[1]] + E && lo[other[1]] < bhi[other[1]] - E)) continue;
            if (result > 0) {
                double off = blo[axis] - hi[axis];
                if (off >= -E && off < result) result = off;
            } else {
                double off = bhi[axis] - lo[axis];
                if (off <= E && off > result) result = off;
            }
        }
        return result;
    }

    private static boolean overlaps(AABB a, AABB b) {
        return a.maxX() > b.minX() + E && a.minX() < b.maxX() - E
                && a.maxY() > b.minY() + E && a.minY() < b.maxY() - E
                && a.maxZ() > b.minZ() + E && a.minZ() < b.maxZ() - E;
    }

    /** Simulates until landing (or maxTicks); returns samples and whether it landed. */
    Sim simulate(State start, double forward, double sideways, boolean jumpFirstTick, int maxTicks) {
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        State s = start.copy();
        samples.add(new ActionTrajectory.Sample(0, new Vector3(s.x, s.y, s.z), new Vector3(s.vx, s.vy, s.vz), s.onGround));
        boolean left = !s.onGround;
        boolean landed = false;
        for (int t = 1; t <= maxTicks; t++) {
            s = step(s, forward, sideways, t == 1 && jumpFirstTick);
            if (!s.onGround) left = true;
            samples.add(new ActionTrajectory.Sample(t, new Vector3(s.x, s.y, s.z), new Vector3(s.vx, s.vy, s.vz), s.onGround));
            if (left && s.onGround) { landed = true; break; }
            if (!left && t >= 2 && s.onGround) { landed = true; break; }
        }
        return new Sim(samples, s, landed);
    }

    record Sim(List<ActionTrajectory.Sample> samples, State state, boolean landed) {}

    // ---------------------------------------------------------------- differential stats

    enum Outcome { TP, FP, TN, FN, UNSUPPORTED, NUMERIC_UNCERTAIN, REFERENCE_FAILED }

    /** Compares the production simulation with the reference for one scenario. */
    record Diff(Outcome outcome, double maxPositionError, double maxVelocityError, int refTicks, int prodTicks, String note) {}

    static Diff compare(IndependentJumpReference ref, State start, double forward, double sideways,
                        boolean jump, int maxTicks,
                        java.util.function.Supplier<JumpDynamics.Simulation> production,
                        java.util.function.Predicate<JumpDynamics.Simulation> accept) {
        Sim refSim;
        try {
            refSim = ref.simulate(start, forward, sideways, jump, maxTicks);
        } catch (RefError e) {
            return new Diff(Outcome.REFERENCE_FAILED, Double.NaN, Double.NaN, 0, 0, e.getMessage());
        } catch (RuntimeException e) {
            return new Diff(Outcome.REFERENCE_FAILED, Double.NaN, Double.NaN, 0, 0, "reference error: " + e);
        }
        JumpDynamics.Simulation prod;
        try {
            prod = production.get();
        } catch (RuntimeException e) {
            return new Diff(Outcome.UNSUPPORTED, Double.NaN, Double.NaN, refSim.samples().size() - 1, 0, "production error: " + e);
        }
        if (!prod.supported()) return new Diff(Outcome.UNSUPPORTED, Double.NaN, Double.NaN,
                refSim.samples().size() - 1, prod.samples().size() - 1, String.valueOf(prod.reason()));
        int refTicks = refSim.samples().size() - 1;
        int prodTicks = prod.samples().size() - 1;
        boolean sameTicks = refTicks == prodTicks;
        double maxPos = 0, maxVel = 0;
        int n = Math.min(refSim.samples().size(), prod.samples().size());
        for (int i = 0; i < n; i++) {
            ActionTrajectory.Sample a = refSim.samples().get(i);
            ActionTrajectory.Sample b = prod.samples().get(i);
            maxPos = Math.max(maxPos, a.position().distance(b.position()));
            maxVel = Math.max(maxVel, a.velocity().distance(b.velocity()));
        }
        boolean agree = sameTicks && maxPos <= 1e-6 && maxVel <= 1e-6;
        boolean disagree = !sameTicks || maxPos > 1e-3 || maxVel > 1e-3;
        boolean accepted = accept.test(prod);
        if (agree) {
            return new Diff(accepted ? Outcome.TP : Outcome.TN, maxPos, maxVel, refTicks, prodTicks, "agree");
        }
        if (disagree) {
            return new Diff(accepted ? Outcome.FP : Outcome.FN, maxPos, maxVel, refTicks, prodTicks, "disagree");
        }
        return new Diff(Outcome.NUMERIC_UNCERTAIN, maxPos, maxVel, refTicks, prodTicks,
                "difference between 1e-6 and 1e-3");
    }
}
