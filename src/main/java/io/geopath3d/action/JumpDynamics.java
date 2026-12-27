package io.geopath3d.action;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * PHASE-21: per-tick discrete movement dynamics, Minecraft-free.
 *
 * The update order follows the observed vanilla 1.21.1 chain (LivingEntity.tickMovement ->
 * travel -> Entity.move). Everything is parameterised by {@link MotionParameters}; no game
 * constant is hardcoded here.
 *
 *   1. velocity components with |v| &lt; zeroThreshold are set to 0 (vanilla 0.003),
 *   2. when jumping && onGround: vy = jumpVelocity; sprinting adds the horizontal jump boost,
 *   3. friction f = onGround ? slipperiness*horizontalDrag : horizontalDrag,
 *      speed = onGround ? groundSpeed*groundSpeedFactor/(f^3) : (sprint ? sprintAirSpeed : airSpeed),
 *      velocity += movementInputToVelocity(input, speed, yaw),
 *   4. move: resolve collisions Y, then the larger horizontal axis, then the other one; the
 *      vanilla auto-step tries collision heights within stepHeight that increase the horizontal
 *      displacement; blocked horizontal velocity components are zeroed, y is left untouched,
 *   5. vy -= gravity, velocity = (vx*f, vy*verticalDrag, vz*f), velocity *= velocityMultiplier.
 *
 * Collision shapes are axis-aligned boxes: a BoxShape (translation only) or the child boxes of
 * a CompoundShape (translation only). Any other shape/rotation yields UNSUPPORTED, never a
 * silent pass.
 */
public final class JumpDynamics {
    private static final double EPS = 1e-7;

    private JumpDynamics() {}

    /** Complete per-tick state of a body (feet reference point). */
    public record State(Vector3 position, Vector3 velocity, boolean onGround, float yawDegrees, boolean sprinting) {
        public State {
            if (position == null || velocity == null) throw new IllegalArgumentException("position/velocity required");
        }
        public static State grounded(Vector3 position) {
            return new State(position, Vector3.ZERO, true, 0f, false);
        }
        public State withYaw(float yaw) { return new State(position, velocity, onGround, yaw, sprinting); }
        public State withSprinting(boolean s) { return new State(position, velocity, onGround, yawDegrees, s); }
    }

    /** Per-tick movement input; forward/sideways in [-1,1], jumping is a one-tick button press. */
    public record TickInput(double forward, double sideways, boolean jumping) {
        public static final TickInput NONE = new TickInput(0, 0, false);
        public static final TickInput JUMP = new TickInput(0, 0, true);
        public static final TickInput FORWARD = new TickInput(1, 0, false);
        public TickInput withJumping(boolean j) { return new TickInput(forward, sideways, j); }
    }

    /** One simulation step. */
    public record StepResult(State state, Vector3 requestedDelta, Vector3 adjustedDelta,
                             boolean hitX, boolean hitZ, boolean groundCollision, boolean steppedUp,
                             boolean supported, String reason) {
        public boolean ok() { return supported; }
        public static StepResult unsupported(String reason) {
            return new StepResult(null, null, null, false, false, false, false, false, reason);
        }
    }

    /** Result of simulating an action until a stop condition or limit. */
    public record Simulation(List<ActionTrajectory.Sample> samples, State state, boolean stopped,
                             boolean supported, String reason) {}

    /** Stop condition evaluated after each tick. */
    public interface StopCondition {
        boolean stop(int tick, State state, boolean leftGround);
    }

    /** Stops on the first grounded tick after the body left the ground (landing). */
    public static final StopCondition ON_LANDING = (tick, state, leftGround) -> leftGround && state.onGround();

    /** Stops after {@code ticks} ticks regardless of state. */
    public static StopCondition afterTicks(int ticks) {
        return (tick, state, leftGround) -> tick >= ticks;
    }

    /** Stops on landing, or when the body stays grounded after a tick without leaving the ground. */
    public static final StopCondition LANDING_OR_REST = (tick, state, leftGround) -> {
        if (leftGround && state.onGround()) return true;
        return !leftGround && tick >= 2 && state.onGround();
    };

    /**
     * PHASE-22: the grounded steady-state velocity of a resting body: after Block.onEntityLand
     * zeroes vy, the travel gravity step re-applies -gravity and drag, giving
     * (0, -gravity*verticalDrag*velocityMultiplier, 0). Horizontal components are clamped to 0.
     */
    public static Vector3 restVelocity(MotionParameters p) {
        if (p == null) throw new IllegalArgumentException("parameters required");
        return new Vector3(0.0, -p.gravity() * p.verticalDrag() * p.velocityMultiplier(), 0.0);
    }

    // ------------------------------------------------------------------ step

    public static StepResult step(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                  State state, TickInput input, double maxTicksGuard) {
        return step(p, world, bodyShape, state, input, maxTicksGuard, EnvironmentMotionQuery.constant(p));
    }

    /**
     * PHASE-22: per-tick step with position-dependent environment parameters. The surface at the
     * pre-move feet position supplies slipperiness, ground speed and jump multiplier; the
     * post-move feet position supplies the velocity multiplier. An unknown/unloaded material
     * makes the step UNSUPPORTED (never a silent default).
     */
    public static StepResult step(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                  State state, TickInput input, double maxTicksGuard,
                                  EnvironmentMotionQuery environment) {
        return step(p, world, bodyShape, state, input, maxTicksGuard, environment, new ArrayList<>());
    }

    /**
     * PHASE-35: same step with a caller-owned collider scratch list (cleared on entry), so the
     * per-tick simulation/verification loop does not allocate a new list every tick.
     */
    public static StepResult step(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                  State state, TickInput input, double maxTicksGuard,
                                  EnvironmentMotionQuery environment, List<AABB> colliders) {
        if (p == null || world == null || bodyShape == null || state == null || input == null)
            throw new IllegalArgumentException("arguments required");
        if (environment == null) return StepResult.unsupported("environment query missing");
        EnvironmentMotionQuery.Surface surface = environment.atFeet(state.position());
        if (surface == null || !surface.known())
            return StepResult.unsupported("environment surface unknown: "
                    + (surface == null ? "null" : surface.reason()));
        AABB localBox = boxOf(bodyShape);
        if (localBox == null) return StepResult.unsupported("body shape is not an axis-aligned box");
        if (!(bodyShape instanceof BoxShape)) return StepResult.unsupported("body shape must be a BoxShape");
        double px = state.position().x(), py = state.position().y(), pz = state.position().z();
        double[] box = BOX_SCRATCH.get();
        box[0] = localBox.minX() + px; box[1] = localBox.minY() + py; box[2] = localBox.minZ() + pz;
        box[3] = localBox.maxX() + px; box[4] = localBox.maxY() + py; box[5] = localBox.maxZ() + pz;

        // 1. velocity zero clamp
        double vx = state.velocity().x(), vy = state.velocity().y(), vz = state.velocity().z();
        double zt = p.velocityZeroThreshold();
        if (zt > 0) {
            if (Math.abs(vx) < zt) vx = 0;
            if (Math.abs(vy) < zt) vy = 0;
            if (Math.abs(vz) < zt) vz = 0;
        }
        boolean onGround = state.onGround();

        // 2. jump impulse
        boolean jumped = false;
        if (input.jumping() && onGround) {
            vy = p.jumpVelocity() * surface.jumpVelocityMultiplier();
            if (state.sprinting() && p.sprintJumpBoost() > 0) {
                double rad = Math.toRadians(state.yawDegrees());
                vx += -Math.sin(rad) * p.sprintJumpBoost();
                vz += Math.cos(rad) * p.sprintJumpBoost();
            }
            jumped = true;
        }

        // 3. friction + input velocity. Vanilla tickMovement multiplies sideways/forward input by
        // 0.98 before travel; getMovementSpeed(f) divides by slipperiness^3 (f = slipperiness),
        // while the friction factor after the move is slipperiness*0.91 on ground.
        double slip = surface.slipperiness();
        double f = onGround ? slip * p.horizontalDrag() : p.horizontalDrag();
        double speed;
        if (onGround) {
            speed = p.groundSpeed() * p.groundSpeedFactor() / (slip * slip * slip);
        } else {
            speed = state.sprinting() ? p.sprintAirSpeed() : p.airSpeed();
        }
        double inScale = p.inputScale();
        // PHASE-38 allocation: inline movementInputToVelocity (same math/order as before) so the
        // per-tick simulation does not allocate an intermediate Vector3.
        {
            double fwdIn = input.forward() * inScale;
            double sideIn = input.sideways() * inScale;
            double lenSq = fwdIn * fwdIn + sideIn * sideIn;
            if (lenSq >= 1e-7) {
                double fwd = fwdIn, side = sideIn;
                if (lenSq > 1.0) {
                    double len = Math.sqrt(lenSq);
                    fwd /= len;
                    side /= len;
                }
                fwd *= speed;
                side *= speed;
                float rad = (float) Math.toRadians(state.yawDegrees());
                double sin = (double) (float) Math.sin(rad);
                double cos = (double) (float) Math.cos(rad);
                vx += side * cos - fwd * sin;
                vz += fwd * cos + side * sin;
            }
        }

        // 4. move with collision resolution
        Vector3 requested = new Vector3(vx, vy, vz);
        colliders.clear();
        // query = box stretched by the signed requested delta and then upward by stepHeight
        double qx0 = box[0] + Math.min(vx, 0), qy0 = box[1] + Math.min(vy, 0), qz0 = box[2] + Math.min(vz, 0);
        double qx1 = box[3] + Math.max(vx, 0), qy1 = box[4] + Math.max(vy, 0) + p.stepHeight(),
                qz1 = box[5] + Math.max(vz, 0);
        String unsupported = collectColliders(world, AABB.of(qx0, qy0, qz0, qx1, qy1, qz1), colliders);
        if (unsupported != null) return StepResult.unsupported(unsupported);

        double[] adjustedOut = ADJ_SCRATCH.get();
        boolean steppedUp = resolveFast(vx, vy, vz, box, colliders, p.stepHeight(), onGround, adjustedOut);
        double ax = adjustedOut[0], ay = adjustedOut[1], az = adjustedOut[2];
        Vector3 adjusted = new Vector3(ax, ay, az);

        boolean hitX = Math.abs(vx - ax) > 1e-7;
        boolean hitZ = Math.abs(vz - az) > 1e-7;
        boolean verticalCollision = Math.abs(vy - ay) > 1e-7;
        // vanilla tests the ORIGINAL delta's y sign for groundCollision
        boolean groundCollision = verticalCollision && vy < 0;

        // horizontal collision zeroes the corresponding velocity component (pre-move velocity)
        if (hitX) vx = 0;
        if (hitZ) vz = 0;
        // vanilla Entity.move calls block.onEntityLand after a downward vertical collision; the
        // default implementation zeroes the vertical velocity (Block.onEntityLand -> multiply(1,0,1)).
        // Without this the residual gravity accumulates forever while standing on the ground.
        if (groundCollision) vy = 0;

        // 5. gravity, drag, velocity multiplier
        vy = vy - p.gravity();
        vx = vx * f;
        vy = vy * p.verticalDrag();
        vz = vz * f;
        Vector3 afterMove = new Vector3(px + ax, py + ay, pz + az);
        EnvironmentMotionQuery.Surface afterSurface = environment.velocityMultiplierAt(afterMove);
        if (afterSurface == null || !afterSurface.known())
            return StepResult.unsupported("environment velocity multiplier unknown: "
                    + (afterSurface == null ? "null" : afterSurface.reason()));
        double mult = afterSurface.velocityMultiplier();
        vx *= mult; vy *= mult; vz *= mult;

        State next = new State(afterMove, new Vector3(vx, vy, vz),
                groundCollision, state.yawDegrees(), state.sprinting());
        return new StepResult(next, requested, adjusted, hitX, hitZ, groundCollision,
                steppedUp, true, null);
    }

    private static Vector3 movementInputToVelocity(double forward, double sideways, double speed, float yawDegrees) {
        double lenSq = forward * forward + sideways * sideways;
        if (lenSq < 1e-7) return Vector3.ZERO;
        double fwd = forward, side = sideways;
        if (lenSq > 1.0) {
            double len = Math.sqrt(lenSq);
            fwd /= len; side /= len;
        }
        fwd *= speed; side *= speed;
        float rad = (float) Math.toRadians(yawDegrees);
        double sin = (double) (float) Math.sin(rad);
        double cos = (double) (float) Math.cos(rad);
        // vanilla: input vector is (sideways, 0, forward); rotate by yaw
        return new Vector3(side * cos - fwd * sin, 0.0, fwd * cos + side * sin);
    }

    // ------------------------------------------------------------------ allocation-light helpers (PHASE-38)

    private static final ThreadLocal<double[]> BOX_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> BOX2_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> STRETCH_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> CUR_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> ADJ_SCRATCH = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> ADJ2_SCRATCH = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> HEIGHT_BUF = ThreadLocal.withInitial(() -> new double[16]);

    private static void stretchBox(double[] box, double dx, double dy, double dz, double[] out) {
        out[0] = dx < 0 ? box[0] + dx : box[0];
        out[3] = dx > 0 ? box[3] + dx : box[3];
        out[1] = dy < 0 ? box[1] + dy : box[1];
        out[4] = dy > 0 ? box[4] + dy : box[4];
        out[2] = dz < 0 ? box[2] + dz : box[2];
        out[5] = dz > 0 ? box[5] + dz : box[5];
    }

    private static boolean overlapsOpen(double[] a, AABB b) {
        return a[3] > b.minX() + EPS && a[0] < b.maxX() - EPS
                && a[4] > b.minY() + EPS && a[1] < b.maxY() - EPS
                && a[5] > b.minZ() + EPS && a[2] < b.maxZ() - EPS;
    }

    private static void translateBox(double[] box, double dx, double dy, double dz) {
        box[0] += dx; box[1] += dy; box[2] += dz; box[3] += dx; box[4] += dy; box[5] += dz;
    }

    /**
     * Allocation-light version of {@link #resolve}: same math and operation order, but the box is
     * a 6-double array {minX,minY,minZ,maxX,maxY,maxZ} and the adjusted delta is written into
     * out[0..2]. Returns whether an auto-step was applied.
     */
    static boolean resolveFast(double dx, double dy, double dz, double[] box,
                               List<AABB> colliders, double stepHeight, boolean onGround, double[] out) {
        resolveAxesFast(dx, dy, dz, box, colliders, out);
        double ax = out[0], ay = out[1], az = out[2];
        boolean hitX = Math.abs(dx - ax) > 1e-7;
        boolean hitZ = Math.abs(dz - az) > 1e-7;
        boolean verticalCollision = Math.abs(dy - ay) > 1e-7;
        boolean groundCollision = verticalCollision && dy < 0;
        if (stepHeight > 0 && (groundCollision || onGround) && (hitX || hitZ)) {
            double[] box2 = BOX2_SCRATCH.get();
            System.arraycopy(box, 0, box2, 0, 6);
            if (groundCollision) { box2[1] += ay; box2[4] += ay; }
            double[] stretchBox = STRETCH_SCRATCH.get();
            stretchBox(box2, dx, stepHeight, dz, stretchBox);
            if (!groundCollision) {
                // stretch(0, -9.999999747378752E-6, 0): negative dy only lowers minY
                stretchBox[1] += -9.999999747378752E-6;
            }
            List<AABB> stepColliders = STEP_SCRATCH.get();
            stepColliders.clear();
            for (AABB c : colliders) if (overlapsOpen(stretchBox, c)) stepColliders.add(c);
            double[] heights = HEIGHT_BUF.get();
            int n = collectStepHeightsFast(box2, stepColliders, stepHeight, (float) ay, heights);
            double[] adj2 = ADJ2_SCRATCH.get();
            for (int i = 0; i < n; i++) {
                resolveAxesFast(dx, heights[i], dz, box2, stepColliders, adj2);
                double h2 = adj2[0] * adj2[0] + adj2[2] * adj2[2];
                if (h2 > ax * ax + az * az) {
                    double yShift = -(box[1] - box2[1]);
                    out[0] = adj2[0]; out[1] = adj2[1] + yShift; out[2] = adj2[2];
                    return true;
                }
            }
        }
        return false;
    }

    private static int collectStepHeightsFast(double[] box2, List<AABB> colliders, double stepHeight,
                                              float dy, double[] heights) {
        int n = 0;
        for (AABB c : colliders) {
            for (int k = 0; k < 2; k++) {
                double y = k == 0 ? c.minY() : c.maxY();
                double h = y - box2[1];
                if (h <= 0) continue;
                if ((float) h == dy) continue;
                if (h > stepHeight) continue;
                boolean dup = false;
                for (int i = 0; i < n; i++) if (Math.abs(heights[i] - h) < 1e-9) { dup = true; break; }
                if (!dup) {
                    if (n == heights.length) heights = java.util.Arrays.copyOf(heights, n * 2);
                    heights[n++] = h;
                }
            }
        }
        // insertion sort (tiny arrays)
        for (int i = 1; i < n; i++) {
            double v = heights[i];
            int j = i - 1;
            while (j >= 0 && heights[j] > v) { heights[j + 1] = heights[j]; j--; }
            heights[j + 1] = v;
        }
        return n;
    }

    private static void resolveAxesFast(double dx, double dy, double dz, double[] box,
                                        List<AABB> colliders, double[] out) {
        double[] cur = CUR_SCRATCH.get();
        System.arraycopy(box, 0, cur, 0, 6);
        if (dy != 0) {
            dy = clipAxisFast(cur, colliders, 1, dy);
            if (dy != 0) translateBox(cur, 0, dy, 0);
        }
        boolean swap = Math.abs(dx) < Math.abs(dz);
        if (swap && dz != 0) {
            dz = clipAxisFast(cur, colliders, 2, dz);
            if (dz != 0) translateBox(cur, 0, 0, dz);
        }
        if (dx != 0) {
            dx = clipAxisFast(cur, colliders, 0, dx);
            if (!swap && dx != 0) translateBox(cur, dx, 0, 0);
        }
        if (!swap && dz != 0) {
            dz = clipAxisFast(cur, colliders, 2, dz);
        }
        out[0] = dx; out[1] = dy; out[2] = dz;
    }

    private static double clipAxisFast(double[] box, List<AABB> colliders, int axis, double d) {
        if (Math.abs(d) < 1e-7) return 0;
        double result = d;
        double aMin0 = axis == 0 ? box[0] : axis == 1 ? box[1] : box[2];
        double aMax0 = axis == 0 ? box[3] : axis == 1 ? box[4] : box[5];
        double bMin0 = axis == 0 ? box[1] : box[0];
        double bMax0 = axis == 0 ? box[4] : box[3];
        double cMin0 = axis == 0 ? box[2] : axis == 1 ? box[2] : box[1];
        double cMax0 = axis == 0 ? box[5] : axis == 1 ? box[5] : box[4];
        for (AABB b : colliders) {
            double bMin = axis == 0 ? b.minY() : b.minX();
            double bMax = axis == 0 ? b.maxY() : b.maxX();
            double cMin = axis == 0 ? b.minZ() : axis == 1 ? b.minZ() : b.minY();
            double cMax = axis == 0 ? b.maxZ() : axis == 1 ? b.maxZ() : b.maxY();
            if (!(bMax0 > bMin + EPS && bMin0 < bMax - EPS)) continue;
            if (!(cMax0 > cMin + EPS && cMin0 < cMax - EPS)) continue;
            double face = axis == 0 ? b.minX() : axis == 1 ? b.minY() : b.minZ();
            double faceMax = axis == 0 ? b.maxX() : axis == 1 ? b.maxY() : b.maxZ();
            if (result > 0) {
                double off = face - aMax0;
                if (off >= -EPS && off < result) result = off;
            } else {
                double off = faceMax - aMin0;
                if (off <= EPS && off > result) result = off;
            }
        }
        return result;
    }

    // ------------------------------------------------------------------ simulation

    /**
     * Simulates from {@code start}. Tick 0 is the start state; each tick appends one sample.
     * The jump input is applied only on the first tick when {@code input.jumping()} is true (a
     * controlled jump is a single-tick button press; a held button would re-jump after the
     * cooldown in the game). The simulation stops when {@code stop} is true or maxTicks is reached.
     */
    public static Simulation simulate(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                      State start, TickInput input, int maxTicks, StopCondition stop) {
        if (p == null || world == null || bodyShape == null || start == null || input == null || stop == null)
            throw new IllegalArgumentException("arguments required");
        if (maxTicks <= 0) throw new IllegalArgumentException("maxTicks must be > 0");
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, start.position(), start.velocity(), start.onGround()));
        State s = start;
        boolean leftGround = !start.onGround();
        for (int t = 1; t <= maxTicks; t++) {
            TickInput in = input;
            if (t > 1 && input.jumping()) in = input.withJumping(false);
            StepResult r = step(p, world, bodyShape, s, in, maxTicks);
            if (!r.ok()) return new Simulation(samples, s, false, false, r.reason());
            s = r.state();
            if (!s.onGround()) leftGround = true;
            samples.add(new ActionTrajectory.Sample(t, s.position(), s.velocity(), s.onGround(),
                    new ActionTrajectory.Control(in.forward(), in.sideways(), in.jumping())));
            if (stop.stop(t, s, leftGround)) {
                return new Simulation(samples, s, true, true, null);
            }
        }
        return new Simulation(samples, s, false, true, "max ticks reached");
    }

    // ------------------------------------------------------------------ collision resolution

    /** PHASE-38: per-thread scratch buffers for the auto-step candidate scan. */
    private static final ThreadLocal<List<AABB>> STEP_SCRATCH = ThreadLocal.withInitial(ArrayList::new);
    private static final ThreadLocal<List<Double>> HEIGHT_SCRATCH = ThreadLocal.withInitial(ArrayList::new);

    /** AABB of an axis-aligned BoxShape in local frame, or null. */
    public static AABB boxOf(Shape3D shape) {
        if (shape instanceof BoxShape b) return b.box();
        return null;
    }

    /**
     * Collects the world-space axis-aligned collision boxes overlapping {@code query}. Returns an
     * unsupported reason when a collision shape/transform cannot be represented as boxes.
     */
    public static String collectColliders(CollisionWorld world, AABB query, List<AABB> out) {
        // PHASE-35: walk the spatial index directly instead of materialising an id list and an
        // object list per query. The consumer may see an object more than once (multi-cell
        // bounds); duplicate colliders are harmless for axis resolution and CCD sweeps.
        final String[] unsupported = {null};
        final io.geopath3d.environment.EnvironmentSnapshot snap = world.snapshot();
        snap.spatialIndex().forEach(query, id -> {
            if (unsupported[0] != null) return;
            CollisionObject o = snap.object(id);
            if (o == null || !o.worldBounds().intersects(query)) return;
            String reason = appendBoxes(o.shape(), o.transform(), out);
            if (reason != null) unsupported[0] = reason;
        });
        return unsupported[0];
    }

    /** Appends the world-space boxes of a shape; returns an unsupported reason or null. */
    public static String appendBoxes(Shape3D shape, Transform3D transform, List<AABB> out) {
        if (shape instanceof CompoundShape c) {
            for (Shape3D child : c.children()) {
                String r = appendBoxes(child, transform, out);
                if (r != null) return r;
            }
            return null;
        }
        if (!(shape instanceof BoxShape b)) return "unsupported collision shape: " + shape.getClass().getSimpleName();
        if (!isTranslationOnly(transform)) return "unsupported rotated collision transform";
        AABB w = b.box().translate(transform.translation());
        if (w.sizeX() > 0 && w.sizeY() > 0 && w.sizeZ() > 0) out.add(w);
        return null;
    }

    public static boolean isTranslationOnly(Transform3D t) {
        return t.rotation().approxEquals(io.geopath3d.math.Quaternion.IDENTITY, io.geopath3d.math.NumericTolerance.DEFAULT)
                || Math.abs(t.rotation().w()) >= 1.0 - 1e-9;
    }

    /** Result of resolving a movement delta against axis-aligned boxes. */
    public static final class MoveResult {
        public final Vector3 adjusted;
        public final boolean steppedUp;
        MoveResult(Vector3 adjusted, boolean steppedUp) { this.adjusted = adjusted; this.steppedUp = steppedUp; }
    }

    /**
     * Vanilla-style collision resolution: Y first, then the larger horizontal axis, then the
     * other, each axis offsetting the box before the next. Includes auto-step, which is gated by
     * (groundCollision || onGround) and (hitX || hitZ) exactly like Entity.move.
     */
    public static MoveResult resolve(Vector3 delta, AABB box, List<AABB> colliders, double stepHeight, boolean onGround) {
        Vector3 adjusted = resolveAxes(delta, box, colliders);
        boolean hitX = Math.abs(delta.x() - adjusted.x()) > 1e-7;
        boolean hitZ = Math.abs(delta.z() - adjusted.z()) > 1e-7;
        boolean verticalCollision = Math.abs(delta.y() - adjusted.y()) > 1e-7;
        boolean groundCollision = verticalCollision && delta.y() < 0;

        if (stepHeight > 0 && (groundCollision || onGround) && (hitX || hitZ)) {
            AABB box2 = groundCollision ? box.translate(0, adjusted.y(), 0) : box;
            AABB stretchBox = box2.stretch(delta.x(), stepHeight, delta.z());
            if (!groundCollision) stretchBox = stretchBox.stretch(0, -9.999999747378752E-6, 0);
            // PHASE-38 allocation: the auto-step candidate lists are per-thread scratch buffers
            // (resolve is a pure function; the buffers are cleared on entry and never escape).
            List<AABB> stepColliders = STEP_SCRATCH.get();
            stepColliders.clear();
            for (AABB c : colliders) {
                if (overlapsOpen(stretchBox, c)) stepColliders.add(c);
            }
            List<Double> heights = collectStepHeights(box2, stepColliders, stepHeight, (float) adjusted.y());
            for (double h : heights) {
                Vector3 adjusted2 = resolveAxes(new Vector3(delta.x(), h, delta.z()), box2, stepColliders);
                if (adjusted2.horizontalDistanceSquared() > adjusted.horizontalDistanceSquared()) {
                    double yShift = -(box.minY() - box2.minY());
                    return new MoveResult(adjusted2.add(0, yShift, 0), true);
                }
            }
        }
        return new MoveResult(adjusted, false);
    }

    private static List<Double> collectStepHeights(AABB box2, List<AABB> colliders, double stepHeight, float dy) {
        List<Double> heights = HEIGHT_SCRATCH.get();
        heights.clear();
        for (AABB c : colliders) {
            double[] ys = {c.minY(), c.maxY()};
            for (double y : ys) {
                double h = y - box2.minY();
                if (h <= 0) continue;
                if ((float) h == dy) continue;
                if (h > stepHeight) continue;
                boolean dup = false;
                for (double e : heights) if (Math.abs(e - h) < 1e-9) { dup = true; break; }
                if (!dup) heights.add(h);
            }
        }
        heights.sort(Comparator.naturalOrder());
        return heights;
    }

    /** Sequential axis resolution identical in order to vanilla adjustMovementForCollisions. */
    public static Vector3 resolveAxes(Vector3 delta, AABB box, List<AABB> colliders) {
        double dx = delta.x(), dy = delta.y(), dz = delta.z();
        AABB cur = box;
        if (dy != 0) {
            dy = clipAxis(cur, colliders, 1, dy);
            if (dy != 0) cur = cur.translate(0, dy, 0);
        }
        boolean swap = Math.abs(dx) < Math.abs(dz);
        if (swap && dz != 0) {
            dz = clipAxis(cur, colliders, 2, dz);
            if (dz != 0) cur = cur.translate(0, 0, dz);
        }
        if (dx != 0) {
            dx = clipAxis(cur, colliders, 0, dx);
            if (!swap && dx != 0) cur = cur.translate(dx, 0, 0);
        }
        if (!swap && dz != 0) {
            dz = clipAxis(cur, colliders, 2, dz);
        }
        return new Vector3(dx, dy, dz);
    }

    /** Clips a single-axis translation against all boxes (vanilla calculateMaxOffset). */
    private static double clipAxis(AABB box, List<AABB> colliders, int axis, double d) {
        if (Math.abs(d) < 1e-7) return 0;
        double result = d;
        double aMin0 = axis == 0 ? box.minX() : axis == 1 ? box.minY() : box.minZ();
        double aMax0 = axis == 0 ? box.maxX() : axis == 1 ? box.maxY() : box.maxZ();
        double bMin0 = axis == 0 ? box.minY() : axis == 1 ? box.minX() : box.minX();
        double bMax0 = axis == 0 ? box.maxY() : axis == 1 ? box.maxX() : box.maxX();
        double cMin0 = axis == 0 ? box.minZ() : axis == 1 ? box.minZ() : box.minY();
        double cMax0 = axis == 0 ? box.maxZ() : axis == 1 ? box.maxZ() : box.maxY();
        for (AABB b : colliders) {
            double bMin = axis == 0 ? b.minY() : axis == 1 ? b.minX() : b.minX();
            double bMax = axis == 0 ? b.maxY() : axis == 1 ? b.maxX() : b.maxX();
            double cMin = axis == 0 ? b.minZ() : axis == 1 ? b.minZ() : b.minY();
            double cMax = axis == 0 ? b.maxZ() : axis == 1 ? b.maxZ() : b.maxY();
            if (!(bMax0 > bMin + EPS && bMin0 < bMax - EPS)) continue;
            if (!(cMax0 > cMin + EPS && cMin0 < cMax - EPS)) continue;
            double face = axis == 0 ? b.minX() : axis == 1 ? b.minY() : b.minZ();
            double faceMax = axis == 0 ? b.maxX() : axis == 1 ? b.maxY() : b.maxZ();
            if (result > 0) {
                double off = face - aMax0;
                if (off >= -EPS && off < result) result = off;
            } else {
                double off = faceMax - aMin0;
                if (off <= EPS && off > result) result = off;
            }
        }
        return result;
    }

    private static boolean overlapsOpen(AABB a, AABB b) {
        return a.maxX() > b.minX() + EPS && a.minX() < b.maxX() - EPS
                && a.maxY() > b.minY() + EPS && a.minY() < b.maxY() - EPS
                && a.maxZ() > b.minZ() + EPS && a.minZ() < b.maxZ() - EPS;
    }
}
