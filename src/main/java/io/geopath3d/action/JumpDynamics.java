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

    /**
     * Complete per-tick state of a body (feet reference point). PHASE-40: {@code sneaking} is
     * the crouch state (sneak ground speed factor, edge back-off, no sprint); the 5-argument
     * constructor is kept for source/binary compatibility and means "not sneaking".
     */
    public record State(Vector3 position, Vector3 velocity, boolean onGround, float yawDegrees,
                        boolean sprinting, boolean sneaking) {
        public State {
            if (position == null || velocity == null) throw new IllegalArgumentException("position/velocity required");
        }
        public State(Vector3 position, Vector3 velocity, boolean onGround, float yawDegrees, boolean sprinting) {
            this(position, velocity, onGround, yawDegrees, sprinting, false);
        }
        public static State grounded(Vector3 position) {
            return new State(position, Vector3.ZERO, true, 0f, false, false);
        }
        public State withYaw(float yaw) { return new State(position, velocity, onGround, yaw, sprinting, sneaking); }
        public State withSprinting(boolean s) { return new State(position, velocity, onGround, yawDegrees, s, sneaking); }
        public State withSneaking(boolean s) { return new State(position, velocity, onGround, yawDegrees, sprinting, s); }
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

    // ------------------------------------------------------------------ PHASE-38 step 3b buffers

    /**
     * PHASE-38 step 3b: flat buffer of world-space axis-aligned collider boxes, six doubles per
     * box ({minX,minY,minZ,maxX,maxY,maxZ}). Reused per thread so a collision query does not
     * allocate an AABB per collider.
     */
    static final class ColliderBuffer {
        double[] boxes = new double[6 * 16];
        int count;

        void clear() { count = 0; }

        void add(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            int i = count * 6;
            if (i + 6 > boxes.length) boxes = java.util.Arrays.copyOf(boxes, boxes.length * 2);
            boxes[i] = minX; boxes[i + 1] = minY; boxes[i + 2] = minZ;
            boxes[i + 3] = maxX; boxes[i + 4] = maxY; boxes[i + 5] = maxZ;
            count++;
        }

        /** Same math as AABB.translate(t) followed by the positive-volume check of appendBoxes. */
        void addTranslated(AABB local, double tx, double ty, double tz) {
            double minX = local.minX() + tx, minY = local.minY() + ty, minZ = local.minZ() + tz;
            double maxX = local.maxX() + tx, maxY = local.maxY() + ty, maxZ = local.maxZ() + tz;
            if (maxX - minX > 0 && maxY - minY > 0 && maxZ - minZ > 0) add(minX, minY, minZ, maxX, maxY, maxZ);
        }
    }

    /**
     * PHASE-38 step 3b: mutable result of the allocation-free step path. Values are valid until
     * the next {@link #stepFast} call on the same thread; copy them out (into samples/buffers)
     * before stepping again.
     */
    static final class FastStep {
        double px, py, pz;       // resulting feet position
        double vx, vy, vz;       // resulting velocity
        double rvx, rvy, rvz;    // requested delta (pre-move velocity after jump/input)
        double ax, ay, az;       // adjusted delta after collision resolution
        boolean onGround;        // resulting onGround (groundCollision of this tick)
        boolean hitX, hitZ, groundCollision, steppedUp, ok;
        String reason;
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
     * PHASE-38 step 3b: delegates to the allocation-free core and only materialises the record
     * result at the boundary; the planner/verifier hot loops use {@link #stepFast} directly.
     */
    public static StepResult step(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                  State state, TickInput input, double maxTicksGuard,
                                  EnvironmentMotionQuery environment, List<AABB> colliders) {
        if (p == null || world == null || bodyShape == null || state == null || input == null)
            throw new IllegalArgumentException("arguments required");
        FastStep out = STEP_BUFFER.get();
        boolean ok = stepCore(p, world, bodyShape,
                state.position().x(), state.position().y(), state.position().z(),
                state.velocity().x(), state.velocity().y(), state.velocity().z(),
                state.onGround(), state.yawDegrees(), state.sprinting(), state.sneaking(),
                input.forward(), input.sideways(), input.jumping(), environment, out, colliders);
        if (!ok) return StepResult.unsupported(out.reason);
        State next = new State(new Vector3(out.px, out.py, out.pz), new Vector3(out.vx, out.vy, out.vz),
                out.onGround, state.yawDegrees(), state.sprinting(), state.sneaking());
        return new StepResult(next, new Vector3(out.rvx, out.rvy, out.rvz),
                new Vector3(out.ax, out.ay, out.az), out.hitX, out.hitZ, out.groundCollision,
                out.steppedUp, true, null);
    }

    /**
     * PHASE-38 step 3b: allocation-free step for the planner/verifier hot loops. Primitive state
     * in, primitive state out in a per-thread buffer; collider boxes live in a per-thread flat
     * double buffer. Same math and operation order as {@link #step}.
     */
    static FastStep stepFast(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                             double px, double py, double pz, double vx, double vy, double vz,
                             boolean onGround, float yawDegrees, boolean sprinting, boolean sneaking,
                             double forward, double sideways, boolean jumping,
                             EnvironmentMotionQuery environment) {
        FastStep out = STEP_BUFFER.get();
        stepCore(p, world, bodyShape, px, py, pz, vx, vy, vz, onGround, yawDegrees, sprinting, sneaking,
                forward, sideways, jumping, environment, out, null);
        return out;
    }

    private static boolean stepCore(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                    double px, double py, double pz, double vx, double vy, double vz,
                                    boolean onGround, float yawDegrees, boolean sprinting, boolean sneaking,
                                    double forward, double sideways, boolean jumping,
                                    EnvironmentMotionQuery environment, FastStep out, List<AABB> colliderSink) {
        out.ok = false;
        out.reason = null;
        out.steppedUp = false;
        if (environment == null) { out.reason = "environment query missing"; return false; }
        EnvironmentMotionQuery.Surface surface = environment.atFeet(px, py, pz);
        if (surface == null || !surface.known()) {
            out.reason = "environment surface unknown: "
                    + (surface == null ? "null" : surface.reason());
            return false;
        }
        AABB localBox = boxOf(bodyShape);
        if (localBox == null) { out.reason = "body shape is not an axis-aligned box"; return false; }
        if (!(bodyShape instanceof BoxShape)) { out.reason = "body shape must be a BoxShape"; return false; }
        double[] box = BOX_SCRATCH.get();
        box[0] = localBox.minX() + px; box[1] = localBox.minY() + py; box[2] = localBox.minZ() + pz;
        box[3] = localBox.maxX() + px; box[4] = localBox.maxY() + py; box[5] = localBox.maxZ() + pz;

        // 1. velocity zero clamp
        double zt = p.velocityZeroThreshold();
        if (zt > 0) {
            if (Math.abs(vx) < zt) vx = 0;
            if (Math.abs(vy) < zt) vy = 0;
            if (Math.abs(vz) < zt) vz = 0;
        }

        // PHASE-40: sneaking cancels sprinting (vanilla sneak/sprint are mutually exclusive)
        boolean effectiveSprint = sprinting && !sneaking;

        // 2. jump impulse
        if (jumping && onGround) {
            vy = p.jumpVelocity() * surface.jumpVelocityMultiplier();
            if (effectiveSprint && p.sprintJumpBoost() > 0) {
                double rad = Math.toRadians(yawDegrees);
                vx += -Math.sin(rad) * p.sprintJumpBoost();
                vz += Math.cos(rad) * p.sprintJumpBoost();
            }
        }

        // 3. friction + input velocity (same math/order as movementInputToVelocity, inlined)
        double slip = surface.slipperiness();
        double f = onGround ? slip * p.horizontalDrag() : p.horizontalDrag();
        double speed;
        if (onGround) {
            speed = p.groundSpeed() * p.groundSpeedFactor() / (slip * slip * slip);
            if (sneaking) {
                speed *= p.sneakGroundSpeedFactor();
            } else if (sprinting) {
                speed *= p.sprintGroundSpeedFactor();
            }
        } else {
            speed = effectiveSprint ? p.sprintAirSpeed() : p.airSpeed();
        }
        double inScale = p.inputScale();
        {
            double fwdIn = forward * inScale;
            double sideIn = sideways * inScale;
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
                float rad = (float) Math.toRadians(yawDegrees);
                double sin = (double) (float) Math.sin(rad);
                double cos = (double) (float) Math.cos(rad);
                vx += side * cos - fwd * sin;
                vz += fwd * cos + side * sin;
            }
        }

        // 4. move with collision resolution
        out.rvx = vx; out.rvy = vy; out.rvz = vz;
        // PHASE-40: sneak edge protection (vanilla LivingEntity.maybeBackOffFromEdge): while
        // sneaking on the ground, back the horizontal delta off in sneakEdgeBackOff steps until
        // the body's shifted-down box overlaps a collider (there is ground below the new spot).
        double moveVx = vx, moveVz = vz;
        if (onGround && sneaking && p.sneakEdgeBackOff() > 0) {
            double bo = p.sneakEdgeBackOff();
            double d = moveVx, e = moveVz;
            while (d != 0.0 && noSupportBelow(world, box, d, 0.0)) {
                if (Math.abs(d) <= bo) { d = 0.0; break; }
                d -= Math.signum(d) * bo;
            }
            while (e != 0.0 && noSupportBelow(world, box, 0.0, e)) {
                if (Math.abs(e) <= bo) { e = 0.0; break; }
                e -= Math.signum(e) * bo;
            }
            while (d != 0.0 && e != 0.0 && noSupportBelow(world, box, d, e)) {
                if (Math.abs(d) <= bo) { d = 0.0; break; }
                if (Math.abs(e) <= bo) { e = 0.0; break; }
                d -= Math.signum(d) * bo;
                e -= Math.signum(e) * bo;
            }
            moveVx = d; moveVz = e;
        }
        ColliderBuffer colliders = STEP_COLLIDERS.get();
        colliders.clear();
        // query = box stretched by the signed requested delta and then upward by stepHeight
        double qx0 = box[0] + Math.min(moveVx, 0), qy0 = box[1] + Math.min(vy, 0), qz0 = box[2] + Math.min(moveVz, 0);
        double qx1 = box[3] + Math.max(moveVx, 0), qy1 = box[4] + Math.max(vy, 0) + p.stepHeight(),
                qz1 = box[5] + Math.max(moveVz, 0);
        String unsupported = collectCollidersFast(world, qx0, qy0, qz0, qx1, qy1, qz1, colliders);
        if (colliderSink != null) {
            colliderSink.clear();
            for (int i = 0; i < colliders.count; i++) {
                int k = i * 6;
                colliderSink.add(AABB.of(colliders.boxes[k], colliders.boxes[k + 1], colliders.boxes[k + 2],
                        colliders.boxes[k + 3], colliders.boxes[k + 4], colliders.boxes[k + 5]));
            }
        }
        if (unsupported != null) { out.reason = unsupported; return false; }

        double[] adjustedOut = ADJ_SCRATCH.get();
        boolean steppedUp = resolveFast(moveVx, vy, moveVz, box, colliders.boxes, colliders.count,
                p.stepHeight(), onGround, adjustedOut);
        double ax = adjustedOut[0], ay = adjustedOut[1], az = adjustedOut[2];

        // hit is measured against the requested (pre-back-off) delta, so a back-off at a sneak
        // edge counts as a horizontal block and zeroes that velocity component below.
        boolean hitX = Math.abs(vx - ax) > 1e-7;
        boolean hitZ = Math.abs(vz - az) > 1e-7;
        boolean verticalCollision = Math.abs(vy - ay) > 1e-7;
        // vanilla tests the ORIGINAL delta's y sign for groundCollision
        boolean groundCollision = verticalCollision && vy < 0;

        // horizontal collision zeroes the corresponding velocity component (pre-move velocity)
        if (hitX) vx = 0;
        if (hitZ) vz = 0;
        if (groundCollision) vy = 0;

        // 5. gravity, drag, velocity multiplier
        vy = vy - p.gravity();
        vx = vx * f;
        vy = vy * p.verticalDrag();
        vz = vz * f;
        double npx = px + ax, npy = py + ay, npz = pz + az;
        EnvironmentMotionQuery.Surface afterSurface = environment.velocityMultiplierAt(npx, npy, npz);
        if (afterSurface == null || !afterSurface.known()) {
            out.reason = "environment velocity multiplier unknown: "
                    + (afterSurface == null ? "null" : afterSurface.reason());
            return false;
        }
        double mult = afterSurface.velocityMultiplier();
        vx *= mult; vy *= mult; vz *= mult;

        out.px = npx; out.py = npy; out.pz = npz;
        out.vx = vx; out.vy = vy; out.vz = vz;
        out.ax = ax; out.ay = ay; out.az = az;
        out.hitX = hitX; out.hitZ = hitZ; out.groundCollision = groundCollision;
        out.onGround = groundCollision;
        out.steppedUp = steppedUp;
        out.ok = true;
        return true;
    }

    /**
     * PHASE-38 step 3b: frozen reference copy of the step implementation before the
     * allocation-free rewrite (AABB query + List<AABB> colliders). Used only by the equivalence
     * test; the public {@link #step} delegates to {@link #stepCore}.
     */
    static StepResult stepReference(MotionParameters p, CollisionWorld world, Shape3D bodyShape,
                                    State state, TickInput input, double maxTicksGuard,
                                    EnvironmentMotionQuery environment) {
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

        double vx = state.velocity().x(), vy = state.velocity().y(), vz = state.velocity().z();
        double zt = p.velocityZeroThreshold();
        if (zt > 0) {
            if (Math.abs(vx) < zt) vx = 0;
            if (Math.abs(vy) < zt) vy = 0;
            if (Math.abs(vz) < zt) vz = 0;
        }
        boolean onGround = state.onGround();
        boolean effectiveSprint = state.sprinting() && !state.sneaking();

        if (input.jumping() && onGround) {
            vy = p.jumpVelocity() * surface.jumpVelocityMultiplier();
            if (effectiveSprint && p.sprintJumpBoost() > 0) {
                double rad = Math.toRadians(state.yawDegrees());
                vx += -Math.sin(rad) * p.sprintJumpBoost();
                vz += Math.cos(rad) * p.sprintJumpBoost();
            }
        }

        double slip = surface.slipperiness();
        double f = onGround ? slip * p.horizontalDrag() : p.horizontalDrag();
        double speed;
        if (onGround) {
            speed = p.groundSpeed() * p.groundSpeedFactor() / (slip * slip * slip);
            if (state.sneaking()) {
                speed *= p.sneakGroundSpeedFactor();
            } else if (state.sprinting()) {
                speed *= p.sprintGroundSpeedFactor();
            }
        } else {
            speed = effectiveSprint ? p.sprintAirSpeed() : p.airSpeed();
        }
        double inScale = p.inputScale();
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

        Vector3 requested = new Vector3(vx, vy, vz);
        double moveVx = vx, moveVz = vz;
        if (onGround && state.sneaking() && p.sneakEdgeBackOff() > 0) {
            double bo = p.sneakEdgeBackOff();
            double d = moveVx, e = moveVz;
            while (d != 0.0 && noSupportBelow(world, box, d, 0.0)) {
                if (Math.abs(d) <= bo) { d = 0.0; break; }
                d -= Math.signum(d) * bo;
            }
            while (e != 0.0 && noSupportBelow(world, box, 0.0, e)) {
                if (Math.abs(e) <= bo) { e = 0.0; break; }
                e -= Math.signum(e) * bo;
            }
            while (d != 0.0 && e != 0.0 && noSupportBelow(world, box, d, e)) {
                if (Math.abs(d) <= bo) { d = 0.0; break; }
                if (Math.abs(e) <= bo) { e = 0.0; break; }
                d -= Math.signum(d) * bo;
                e -= Math.signum(e) * bo;
            }
            moveVx = d; moveVz = e;
        }
        List<AABB> colliders = new ArrayList<>();
        double qx0 = box[0] + Math.min(moveVx, 0), qy0 = box[1] + Math.min(vy, 0), qz0 = box[2] + Math.min(moveVz, 0);
        double qx1 = box[3] + Math.max(moveVx, 0), qy1 = box[4] + Math.max(vy, 0) + p.stepHeight(),
                qz1 = box[5] + Math.max(moveVz, 0);
        String unsupported = collectColliders(world, AABB.of(qx0, qy0, qz0, qx1, qy1, qz1), colliders);
        if (unsupported != null) return StepResult.unsupported(unsupported);

        double[] adjustedOut = ADJ_SCRATCH.get();
        boolean steppedUp = resolveFast(moveVx, vy, moveVz, box, colliders, p.stepHeight(), onGround, adjustedOut);
        double ax = adjustedOut[0], ay = adjustedOut[1], az = adjustedOut[2];
        Vector3 adjusted = new Vector3(ax, ay, az);

        boolean hitX = Math.abs(vx - ax) > 1e-7;
        boolean hitZ = Math.abs(vz - az) > 1e-7;
        boolean verticalCollision = Math.abs(vy - ay) > 1e-7;
        boolean groundCollision = verticalCollision && vy < 0;

        if (hitX) vx = 0;
        if (hitZ) vz = 0;
        if (groundCollision) vy = 0;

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
                groundCollision, state.yawDegrees(), state.sprinting(), state.sneaking());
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

    private static final ThreadLocal<ColliderBuffer> SNEAK_COLLIDERS = ThreadLocal.withInitial(ColliderBuffer::new);

    /**
     * PHASE-40: true when the body box translated by (dx, 0, dz) and moved down by one block
     * has NO positive overlap with any collider (i.e. there is no ground within one block below
     * the candidate position). Used by the sneak edge back-off. Unsupported shapes are
     * conservatively treated as ground (no back-off).
     */
    private static boolean noSupportBelow(CollisionWorld world, double[] box, double dx, double dz) {
        double qx0 = box[0] + dx, qx1 = box[3] + dx;
        double qy0 = box[1] - 1.0, qy1 = box[4] - 1.0;
        double qz0 = box[2] + dz, qz1 = box[5] + dz;
        ColliderBuffer cs = SNEAK_COLLIDERS.get();
        cs.clear();
        if (collectCollidersFast(world, qx0, qy0, qz0, qx1, qy1, qz1, cs) != null) return false;
        for (int i = 0; i < cs.count; i++) {
            int o = i * 6;
            if (cs.boxes[o] < qx1 && cs.boxes[o + 3] > qx0
                    && cs.boxes[o + 1] < qy1 && cs.boxes[o + 4] > qy0
                    && cs.boxes[o + 2] < qz1 && cs.boxes[o + 5] > qz0) return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ allocation-light helpers (PHASE-38)

    private static final ThreadLocal<double[]> BOX_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> BOX2_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> STRETCH_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> CUR_SCRATCH = ThreadLocal.withInitial(() -> new double[6]);
    private static final ThreadLocal<double[]> ADJ_SCRATCH = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<double[]> ADJ2_SCRATCH = ThreadLocal.withInitial(() -> new double[3]);
    private static final ThreadLocal<FastStep> STEP_BUFFER = ThreadLocal.withInitial(FastStep::new);
    private static final ThreadLocal<ColliderBuffer> STEP_COLLIDERS = ThreadLocal.withInitial(ColliderBuffer::new);
    private static final ThreadLocal<ColliderBuffer> LIST_COLLIDER_BUFFER = ThreadLocal.withInitial(ColliderBuffer::new);
    private static final ThreadLocal<ColliderBuffer> STEP_COLLIDER_BUF = ThreadLocal.withInitial(ColliderBuffer::new);
    private static final ThreadLocal<BoxCollector> BOX_COLLECTOR = ThreadLocal.withInitial(BoxCollector::new);

    /** Growable per-thread double list for the auto-step candidate heights. */
    private static final class DoubleList {
        double[] data = new double[16];
        int count;
    }

    private static final ThreadLocal<DoubleList> HEIGHT_LIST = ThreadLocal.withInitial(DoubleList::new);

    private static void stretchBox(double[] box, double dx, double dy, double dz, double[] out) {
        out[0] = dx < 0 ? box[0] + dx : box[0];
        out[3] = dx > 0 ? box[3] + dx : box[3];
        out[1] = dy < 0 ? box[1] + dy : box[1];
        out[4] = dy > 0 ? box[4] + dy : box[4];
        out[2] = dz < 0 ? box[2] + dz : box[2];
        out[5] = dz > 0 ? box[5] + dz : box[5];
    }

    /** Overlap of box a (6 doubles) with collider box at offset o in a flat double buffer. */
    private static boolean overlapsOpen(double[] a, double[] b, int o) {
        return a[3] > b[o] + EPS && a[0] < b[o + 3] - EPS
                && a[4] > b[o + 1] + EPS && a[1] < b[o + 4] - EPS
                && a[5] > b[o + 2] + EPS && a[2] < b[o + 5] - EPS;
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
        ColliderBuffer buf = LIST_COLLIDER_BUFFER.get();
        buf.clear();
        for (AABB c : colliders) buf.add(c.minX(), c.minY(), c.minZ(), c.maxX(), c.maxY(), c.maxZ());
        return resolveFast(dx, dy, dz, box, buf.boxes, buf.count, stepHeight, onGround, out);
    }

    /** PHASE-38 step 3b: same as above over a flat collider buffer (no AABB allocation). */
    static boolean resolveFast(double dx, double dy, double dz, double[] box,
                               double[] colliders, int colliderCount, double stepHeight,
                               boolean onGround, double[] out) {
        resolveAxesFast(dx, dy, dz, box, colliders, colliderCount, out);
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
            ColliderBuffer stepColliders = STEP_COLLIDER_BUF.get();
            stepColliders.clear();
            for (int i = 0; i < colliderCount; i++) {
                if (overlapsOpen(stretchBox, colliders, i * 6)) {
                    int o = i * 6;
                    stepColliders.add(colliders[o], colliders[o + 1], colliders[o + 2],
                            colliders[o + 3], colliders[o + 4], colliders[o + 5]);
                }
            }
            DoubleList heights = HEIGHT_LIST.get();
            int n = collectStepHeightsFast(box2, stepColliders.boxes, stepColliders.count,
                    stepHeight, (float) ay, heights);
            double[] adj2 = ADJ2_SCRATCH.get();
            for (int i = 0; i < n; i++) {
                resolveAxesFast(dx, heights.data[i], dz, box2, stepColliders.boxes, stepColliders.count, adj2);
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

    private static int collectStepHeightsFast(double[] box2, double[] colliders, int colliderCount,
                                              double stepHeight, float dy, DoubleList heights) {
        heights.count = 0;
        for (int ci = 0; ci < colliderCount; ci++) {
            int o = ci * 6;
            for (int k = 0; k < 2; k++) {
                double y = k == 0 ? colliders[o + 1] : colliders[o + 4];
                double h = y - box2[1];
                if (h <= 0) continue;
                if ((float) h == dy) continue;
                if (h > stepHeight) continue;
                boolean dup = false;
                for (int i = 0; i < heights.count; i++)
                    if (Math.abs(heights.data[i] - h) < 1e-9) { dup = true; break; }
                if (!dup) {
                    if (heights.count == heights.data.length)
                        heights.data = java.util.Arrays.copyOf(heights.data, heights.count * 2);
                    heights.data[heights.count++] = h;
                }
            }
        }
        // insertion sort (tiny arrays)
        for (int i = 1; i < heights.count; i++) {
            double v = heights.data[i];
            int j = i - 1;
            while (j >= 0 && heights.data[j] > v) { heights.data[j + 1] = heights.data[j]; j--; }
            heights.data[j + 1] = v;
        }
        return heights.count;
    }

    private static void resolveAxesFast(double dx, double dy, double dz, double[] box,
                                        double[] colliders, int colliderCount, double[] out) {
        double[] cur = CUR_SCRATCH.get();
        System.arraycopy(box, 0, cur, 0, 6);
        if (dy != 0) {
            dy = clipAxisFast(cur, colliders, colliderCount, 1, dy);
            if (dy != 0) translateBox(cur, 0, dy, 0);
        }
        boolean swap = Math.abs(dx) < Math.abs(dz);
        if (swap && dz != 0) {
            dz = clipAxisFast(cur, colliders, colliderCount, 2, dz);
            if (dz != 0) translateBox(cur, 0, 0, dz);
        }
        if (dx != 0) {
            dx = clipAxisFast(cur, colliders, colliderCount, 0, dx);
            if (!swap && dx != 0) translateBox(cur, dx, 0, 0);
        }
        if (!swap && dz != 0) {
            dz = clipAxisFast(cur, colliders, colliderCount, 2, dz);
        }
        out[0] = dx; out[1] = dy; out[2] = dz;
    }

    private static double clipAxisFast(double[] box, double[] colliders, int colliderCount, int axis, double d) {
        if (Math.abs(d) < 1e-7) return 0;
        double result = d;
        double aMin0 = axis == 0 ? box[0] : axis == 1 ? box[1] : box[2];
        double aMax0 = axis == 0 ? box[3] : axis == 1 ? box[4] : box[5];
        double bMin0 = axis == 0 ? box[1] : box[0];
        double bMax0 = axis == 0 ? box[4] : box[3];
        double cMin0 = axis == 0 ? box[2] : axis == 1 ? box[2] : box[1];
        double cMax0 = axis == 0 ? box[5] : axis == 1 ? box[5] : box[4];
        for (int ci = 0; ci < colliderCount; ci++) {
            int o = ci * 6;
            double bMin = axis == 0 ? colliders[o + 1] : colliders[o];
            double bMax = axis == 0 ? colliders[o + 4] : colliders[o + 3];
            double cMin = axis == 0 ? colliders[o + 2] : axis == 1 ? colliders[o + 2] : colliders[o + 1];
            double cMax = axis == 0 ? colliders[o + 5] : axis == 1 ? colliders[o + 5] : colliders[o + 4];
            if (!(bMax0 > bMin + EPS && bMin0 < bMax - EPS)) continue;
            if (!(cMax0 > cMin + EPS && cMin0 < cMax - EPS)) continue;
            double face = axis == 0 ? colliders[o] : axis == 1 ? colliders[o + 1] : colliders[o + 2];
            double faceMax = axis == 0 ? colliders[o + 3] : axis == 1 ? colliders[o + 4] : colliders[o + 5];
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

    // ------------------------------------------------------------------ allocation-free collider collection (PHASE-38 step 3b)

    /** Per-thread consumer used by {@link #collectCollidersFast} (avoids a capturing lambda). */
    private static final class BoxCollector implements java.util.function.LongConsumer {
        io.geopath3d.environment.EnvironmentSnapshot snap;
        double minX, minY, minZ, maxX, maxY, maxZ;
        ColliderBuffer out;
        String unsupported;

        @Override public void accept(long id) {
            if (unsupported != null) return;
            CollisionObject o = snap.object(id);
            if (o == null) return;
            AABB wb = o.worldBounds();
            if (!(wb.minX() <= maxX && wb.maxX() >= minX
                    && wb.minY() <= maxY && wb.maxY() >= minY
                    && wb.minZ() <= maxZ && wb.maxZ() >= minZ)) return;
            unsupported = appendBoxesFast(o.shape(), o.transform(), out);
        }
    }

    /**
     * PHASE-38 step 3b: allocation-free variant of {@link #collectColliders}. The query is a
     * double tuple and the output is a flat {@link ColliderBuffer}; the appended boxes and
     * unsupported reasons are identical to the AABB/List version.
     */
    static String collectCollidersFast(CollisionWorld world, double minX, double minY, double minZ,
                                       double maxX, double maxY, double maxZ, ColliderBuffer out) {
        BoxCollector collector = BOX_COLLECTOR.get();
        collector.snap = world.snapshot();
        collector.minX = minX; collector.minY = minY; collector.minZ = minZ;
        collector.maxX = maxX; collector.maxY = maxY; collector.maxZ = maxZ;
        collector.out = out;
        collector.unsupported = null;
        collector.snap.spatialIndex().forEachBox(minX, minY, minZ, maxX, maxY, maxZ, collector);
        return collector.unsupported;
    }

    /** Appends the world-space boxes of a shape into a flat buffer; same rules as appendBoxes. */
    static String appendBoxesFast(Shape3D shape, Transform3D transform, ColliderBuffer out) {
        if (shape instanceof CompoundShape c) {
            for (Shape3D child : c.children()) {
                String r = appendBoxesFast(child, transform, out);
                if (r != null) return r;
            }
            return null;
        }
        if (!(shape instanceof BoxShape b)) return "unsupported collision shape: " + shape.getClass().getSimpleName();
        if (!isTranslationOnly(transform)) return "unsupported rotated collision transform";
        Vector3 t = transform.translation();
        out.addTranslated(b.box(), t.x(), t.y(), t.z());
        return null;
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
