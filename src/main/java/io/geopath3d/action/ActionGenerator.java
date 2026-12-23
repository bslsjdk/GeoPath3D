package io.geopath3d.action;

import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;
import io.geopath3d.movement.MovementProfile;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-21: builds macro actions (WALK / STEP_UP / STEP_DOWN / JUMP / FALL) between grounded
 * positions from the profile's per-tick motion parameters and the real collision environment.
 *
 * Ground moves are produced by the per-tick dynamics with a forward input toward the target
 * (so auto-step, slopes of stairs and drops are the real ones), a jump is one jump tick followed
 * by airborne dynamics, and a fall is a walk-off followed by free fall. Every produced action is
 * checked by {@link ActionTrajectoryVerifier}; a rejected action is never returned.
 */
public final class ActionGenerator {
    /** Horizontal tolerance for a ground move to be considered at its target. */
    public static final double DEFAULT_TOLERANCE = 0.12;
    /** Horizontal tolerance for a jump/fall landing spot to match the target. */
    public static final double LANDING_TOLERANCE = 0.35;

    public record Result(Action action, String reason) {
        public boolean ok() { return action != null; }
        public static Result reject(String reason) { return new Result(null, reason); }
    }

    private final MovementProfile profile;
    private final CollisionWorld world;
    private final MotionParameters motion;
    private final BoxShape body;
    private final ActionTrajectoryVerifier verifier;
    private final double tolerance;
    private final int maxTicks;

    public ActionGenerator(MovementProfile profile, CollisionWorld world) {
        this(profile, world, DEFAULT_TOLERANCE, 80);
    }

    public ActionGenerator(MovementProfile profile, CollisionWorld world, double tolerance, int maxTicks) {
        if (profile == null || world == null) throw new IllegalArgumentException("profile and world required");
        if (profile.motion() == null) throw new IllegalArgumentException("profile has no motion parameters");
        Shape3D shape = profile.collisionShape();
        if (!(shape instanceof BoxShape b)) throw new IllegalArgumentException("body shape must be a BoxShape");
        this.profile = profile;
        this.world = world;
        this.motion = profile.motion();
        this.body = b;
        this.verifier = new ActionTrajectoryVerifier(world, profile);
        this.tolerance = tolerance;
        this.maxTicks = maxTicks;
    }

    /**
     * Generates the best macro action from {@code from} to {@code to}. Ground moves are tried
     * first; when they fail and {@code allowJump} is true, a jump is tried. A jump/fall landing
     * may be within {@link #LANDING_TOLERANCE} of the target.
     */
    public Result generate(Vector3 from, Vector3 to, boolean allowJump) {
        if (from == null || to == null) return Result.reject("positions required");
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        double dy = to.y() - from.y();
        if (horizontal < 1e-9 && Math.abs(dy) < 1e-9) return Result.reject("zero-length move");
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        boolean canGround = dy <= motion.stepHeight() + 1e-9;
        Result ground = canGround ? walk(from, to, yaw, horizontal, false) : Result.reject("target above step height");
        if (ground.ok()) return ground;
        if (allowJump && dy >= -0.2 && dy <= 1.35) {
            Result jump = jump(from, to, yaw, horizontal);
            if (jump.ok()) return jump;
            if (!ground.ok() && !jump.ok()) return Result.reject("no action: ground=" + ground.reason() + "; jump=" + jump.reason());
        }
        return ground.ok() ? ground : Result.reject("no action: " + ground.reason());
    }

    /** Generates a jump action regardless of whether a ground move would work. */
    public Result generateJump(Vector3 from, Vector3 to) {
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        return jump(from, to, yaw, horizontal);
    }

    /** Generates a fall action (walk off an edge or drop straight down). */
    public Result generateFall(Vector3 from, Vector3 to) {
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        return walk(from, to, yaw, horizontal, true);
    }

    private Result walk(Vector3 from, Vector3 to, float yaw, double horizontal, boolean forceFall) {
        if (!profile.requiresGroundSupport() || !supported(from))
            return Result.reject("start lacks ground support");
        JumpDynamics.State s = new JumpDynamics.State(from, Vector3.ZERO, true, yaw, false);
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, s.position(), s.velocity(), s.onGround()));
        boolean steppedUp = false, dropped = false;
        int stalled = 0;
        double prevDist = Double.MAX_VALUE;
        double ux = dxUnit(from, to, true), uz = dxUnit(from, to, false);
        for (int t = 1; t <= maxTicks; t++) {
            double forward = horizontal < 1e-9 ? 0.0 : 1.0;
            JumpDynamics.StepResult r = JumpDynamics.step(motion, world, body, s, new JumpDynamics.TickInput(forward, 0, false), maxTicks);
            if (!r.ok()) return Result.reject("walk step unsupported: " + r.reason());
            if (r.steppedUp()) steppedUp = true;
            s = r.state();
            samples.add(new ActionTrajectory.Sample(t, s.position(), s.velocity(), s.onGround()));
            double dist = Math.hypot(to.x() - s.position().x(), to.z() - s.position().z());
            if (!s.onGround()) dropped = true;
            if (s.onGround()) {
                boolean falling = dropped || forceFall;
                double targetDist = Math.hypot(to.x() - s.position().x(), to.z() - s.position().z());
                double alongNow = (s.position().x() - from.x()) * ux + (s.position().z() - from.z()) * uz;
                boolean landed = Math.abs(s.position().y() - to.y()) <= 0.1
                        && (falling ? targetDist <= LANDING_TOLERANCE || (dropped && targetDist <= 1.0 && s.position().y() < from.y() - 1e-6)
                                    : targetDist <= tolerance);
                // Overshooting a short target by at most the landing tolerance is still the same
                // physical arrival; beyond that the walk is genuinely past the requested point.
                if (landed && !falling && alongNow > horizontal + LANDING_TOLERANCE)
                    return Result.reject("overshot target by " + (alongNow - horizontal));
                if (landed) {
                    // A fall/step-down lands where physics puts it: the action end is the real
                    // landing point, not the requested target (the caller continues from there).
                    return finish(samples, from, s.position(), yaw, false, steppedUp, s, horizontal < 1e-9 ? 0.0 : 1.0);
                }
                double along = (s.position().x() - from.x()) * ux + (s.position().z() - from.z()) * uz;
                if (!falling && along > horizontal + 0.4 && Math.abs(s.position().y() - to.y()) <= 0.1) {
                    return Result.reject("overshot target by " + (along - horizontal));
                }
                // A short step that lands within tolerance but slightly past the target is accepted
                // by the landed branch above; only a true miss is rejected here.
            }
            if (s.onGround()) {
                if (dist > prevDist - 1e-6) stalled++; else stalled = 0;
                if (stalled >= 6) return Result.reject("blocked before reaching target");
            } else {
                stalled = 0;
            }
            prevDist = dist;
        }
        return Result.reject("walk did not reach target within " + maxTicks + " ticks");
    }

    private static double dxUnit(Vector3 from, Vector3 to, boolean x) {
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double h = Math.hypot(dx, dz);
        if (h < 1e-9) return 0;
        return x ? dx / h : dz / h;
    }

    private Result jump(Vector3 from, Vector3 to, float yaw, double horizontal) {
        if (!profile.requiresGroundSupport() || !supported(from))
            return Result.reject("start lacks ground support");
        JumpDynamics.State s = new JumpDynamics.State(from, Vector3.ZERO, true, yaw, false);
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, s.position(), s.velocity(), s.onGround()));
        boolean leftGround = false;
        double forward = horizontal < 1e-9 ? 0.0 : 1.0;
        for (int t = 1; t <= maxTicks; t++) {
            JumpDynamics.TickInput in = new JumpDynamics.TickInput(forward, 0, t == 1);
            JumpDynamics.StepResult r = JumpDynamics.step(motion, world, body, s, in, maxTicks);
            if (!r.ok()) return Result.reject("jump step unsupported: " + r.reason());
            s = r.state();
            if (!s.onGround()) leftGround = true;
            samples.add(new ActionTrajectory.Sample(t, s.position(), s.velocity(), s.onGround()));
            if (leftGround && s.onGround()) {
                double dist = Math.hypot(to.x() - s.position().x(), to.z() - s.position().z());
                if (dist > LANDING_TOLERANCE) return Result.reject("landed " + dist + " away from target");
                if (Math.abs(s.position().y() - to.y()) > 0.12) return Result.reject("landed at wrong height");
                return finish(samples, from, s.position(), yaw, true, false, s, forward);
            }
        }
        return Result.reject("jump did not land within " + maxTicks + " ticks");
    }

    private Result finish(List<ActionTrajectory.Sample> samples, Vector3 from, Vector3 end, float yaw,
                          boolean jump, boolean stepped, JumpDynamics.State endState) {
        return finish(samples, from, end, yaw, jump, stepped, endState, 1.0);
    }

    private Result finish(List<ActionTrajectory.Sample> samples, Vector3 from, Vector3 end, float yaw,
                          boolean jump, boolean stepped, JumpDynamics.State endState, double forward) {
        if (!endState.onGround()) return Result.reject("action does not end on ground");
        if (profile.requiresGroundSupport() && !supported(end))
            return Result.reject("end lacks ground support");
        int ticks = samples.size() - 1;
        if (ticks <= 0) return Result.reject("no ticks");
        double dy = end.y() - from.y();
        ActionKind kind;
        if (jump) kind = ActionKind.JUMP;
        else if (stepped || dy > 1e-6) kind = ActionKind.STEP_UP;
        else if (dy < -1e-6) kind = (from.y() - end.y()) <= motion.stepHeight() + 1e-9 ? ActionKind.STEP_DOWN : ActionKind.FALL;
        else kind = ActionKind.WALK;
        Map<String, String> params = new LinkedHashMap<>();
        params.put("yaw", Float.toString(yaw));
        params.put("forward", Double.toString(forward));
        params.put("residualVy", Double.toString(endState.velocity().y()));
        params.put("kind", kind.name());
        Action action = new Action(kind, from, end, ticks, Vector3.ZERO, Vector3.ZERO,
                MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(samples),
                params, ticks);
        ActionTrajectoryVerifier.Result vr = verifier.verify(action);
        if (vr.status() == ActionTrajectoryVerifier.Status.UNSUPPORTED)
            return Result.reject("verifier unsupported: " + vr.reason());
        if (!vr.valid()) return Result.reject("verifier rejected: " + vr.reason());
        return new Result(action, "");
    }

    private boolean supported(Vector3 pos) {
        return new io.geopath3d.movement.SupportModel(world, world.defaultPolicy()).isSupported(profile, pos);
    }

    /** Approximate steady-state walking speed for cost estimates. */
    public double steadySpeed() {
        return motion.effectiveGroundSpeed() * motion.inputScale() / (1.0 - motion.groundFriction());
    }
}
