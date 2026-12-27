package io.geopath3d.action;

import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.collision.SweepResult;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-21: independent verification of an {@link Action} trajectory against the static
 * environment. It re-checks every tick's displacement with swept collisions (Y first, then the
 * horizontal part, matching the order in which the dynamics resolves a move), checks headroom
 * with the full body shape, checks ground support at every grounded sample and at the action
 * endpoints, and checks the macro boundary invariants.
 *
 * The verifier never trusts the trajectory: an UNSUPPORTED shape/transform or an unsupported
 * sweep is reported as {@link Status#UNSUPPORTED} and never counts as a pass.
 */
public final class ActionTrajectoryVerifier {
    public enum Status { VALID, INVALID, UNSUPPORTED }

    public record Result(Status status, String reason, int ticksChecked) {
        public boolean valid() { return status == Status.VALID; }
        public static Result valid(int ticks) { return new Result(Status.VALID, "", ticks); }
        public static Result invalid(String reason, int ticks) { return new Result(Status.INVALID, reason, ticks); }
        public static Result unsupported(String reason, int ticks) { return new Result(Status.UNSUPPORTED, reason, ticks); }
    }

    private final CollisionWorld world;
    private final ContinuousCollisionDetector ccd;
    private final ContactPolicy policy;
    private final SupportModel supportModel;
    private final MovementProfile profile;

    public ActionTrajectoryVerifier(CollisionWorld world, MovementProfile profile, ContactPolicy policy) {
        if (world == null || profile == null || policy == null) throw new IllegalArgumentException("arguments required");
        this.world = world;
        this.profile = profile;
        this.policy = policy;
        this.ccd = new ContinuousCollisionDetector();
        this.supportModel = new SupportModel(world, policy);
    }

    public ActionTrajectoryVerifier(CollisionWorld world, MovementProfile profile) {
        this(world, profile, world.defaultPolicy());
    }

    // PHASE-38 allocation: per-verifier scratch lists (verifier instances are single-threaded).
    private final List<AABB> replayColliders = new ArrayList<>();
    private final List<AABB> sweepColliders = new ArrayList<>();

    public Result verify(Action action) {
        if (action == null) return Result.invalid("action is null", 0);
        if (profile.motion() == null) return Result.unsupported("profile has no motion parameters", 0);
        Shape3D shape = profile.collisionShape();
        if (!(shape instanceof BoxShape body)) return Result.unsupported("body shape must be a BoxShape", 0);
        if (action.trajectory().ticks() != action.ticks())
            return Result.invalid("action ticks " + action.ticks() + " != trajectory ticks " + action.trajectory().ticks(), 0);
        if (!action.start().equals(action.trajectory().start().position()))
            return Result.invalid("action start != trajectory start", 0);
        if (!action.end().equals(action.trajectory().end().position()))
            return Result.invalid("action end != trajectory end", 0);
        if (!action.isMacroBoundary())
            return Result.invalid("action does not start/end grounded at rest", 0);
        if (!action.startState().equals(io.geopath3d.motion.MotionState.GROUNDED)
                || !action.endState().equals(io.geopath3d.motion.MotionState.GROUNDED))
            return Result.invalid("action must start and end GROUNDED", 0);

        List<ActionTrajectory.Sample> samples = action.trajectory().samples();
        if (samples.size() < 2) return Result.invalid("trajectory too short", 0);
        if (!finite(action.start()) || !finite(action.end())) return Result.invalid("non-finite action position", 0);
        // PHASE-22: the declared boundary velocities must be the real sampled velocities.
        if (!sameVector(action.initialVelocity(), samples.get(0).velocity()))
            return Result.invalid("initialVelocity " + action.initialVelocity()
                    + " != first sample velocity " + samples.get(0).velocity(), 0);
        if (!sameVector(action.terminalVelocity(), samples.get(samples.size() - 1).velocity()))
            return Result.invalid("terminalVelocity " + action.terminalVelocity()
                    + " != last sample velocity " + samples.get(samples.size() - 1).velocity(), 0);
        if (!samples.get(0).onGround() || !samples.get(samples.size() - 1).onGround())
            return Result.invalid("action must start and end on the ground", 0);
        if (!samples.get(0).control().equals(ActionTrajectory.Control.NONE))
            return Result.invalid("start sample must carry no control input", 0);
        // Replay the recorded per-tick controls with the dynamics: a trajectory whose inputs do
        // not reproduce its own samples is rejected. The verifier re-simulates independently of
        // the generator and does not trust the stored positions.
        MotionParameters motion = profile.motion();
        EnvironmentMotionQuery environment = profile.environmentQuery() != null
                ? profile.environmentQuery() : EnvironmentMotionQuery.constant(motion);
        float yaw = parseYaw(action.params().get("yaw"));
        JumpDynamics.State replay = new JumpDynamics.State(samples.get(0).position(), samples.get(0).velocity(),
                samples.get(0).onGround(), yaw, false);
        replayColliders.clear();
        for (int i = 1; i < samples.size(); i++) {
            ActionTrajectory.Control c = samples.get(i).control();
            if (c.jumping() && i != 1)
                return Result.invalid("jump input is only allowed on tick 1, found at tick " + i, 0);
            JumpDynamics.StepResult sr = JumpDynamics.step(motion, world, shape, replay,
                    new JumpDynamics.TickInput(c.forward(), c.sideways(), c.jumping()), action.ticks(), environment,
                    replayColliders);
            if (!sr.ok()) return Result.unsupported("replay unsupported at tick " + i + ": " + sr.reason(), 0);
            replay = sr.state();
            ActionTrajectory.Sample actual = samples.get(i);
            if (!sameVector(replay.position(), actual.position())
                    || !sameVector(replay.velocity(), actual.velocity())
                    || replay.onGround() != actual.onGround())
                return Result.invalid("tick " + i + " does not match replayed dynamics: control=" + c
                        + " replay=" + replay + " sample=" + actual, 0);
        }

        int ticks = 0;
        // start and end support (macro boundary on a support surface)
        if (profile.requiresGroundSupport()) {
            if (!supportModel.isSupported(profile, action.start()))
                return Result.invalid("start lacks ground support", 0);
            if (!supportModel.isSupported(profile, action.end()))
                return Result.invalid("end lacks ground support", 0);
        }
        // PHASE-35: per-action broad phase. All sample bodies and all per-axis swept boxes of
        // this action lie inside the union of the sample body bounds, so one collider query
        // serves the whole action. Every per-tick narrow-phase check is still performed.
        // A non-box shape anywhere in that union falls back to the exact per-query path.
        AABB actionBounds = null;
        for (ActionTrajectory.Sample s : samples) {
            AABB b = body.worldBounds(Transform3D.translation(s.position()));
            actionBounds = actionBounds == null ? b : actionBounds.union(b);
        }
        List<AABB> actionColliders = new ArrayList<>();
        boolean broadPhaseOk = actionBounds != null
                && JumpDynamics.collectColliders(world, actionBounds, actionColliders) == null;
        sweepColliders.clear();
        for (int i = 0; i < samples.size(); i++) {
            ActionTrajectory.Sample s = samples.get(i);
            if (s.tick() != i) return Result.invalid("non-contiguous tick " + s.tick() + " at index " + i, ticks);
            if (!finite(s.position()) || !finite(s.velocity()))
                return Result.invalid("non-finite sample at tick " + i, ticks);
            // static body overlap at the sample (excluding touching)
            if (broadPhaseOk) {
                AABB bodyAt = body.worldBounds(Transform3D.translation(s.position()));
                for (AABB c : actionColliders) {
                    if (!c.intersects(bodyAt)) continue;
                    if (policy.isCollision(world.detector().boxBoxState(bodyAt, c)))
                        return Result.invalid("body overlaps environment at tick " + i, ticks);
                }
            } else {
                CollisionResult at = world.firstBlocking(shape, Transform3D.translation(s.position()), policy);
                if (at != null && !at.supported()) return Result.unsupported("collision unsupported at tick " + i + ": " + at.unsupportedReason(), ticks);
                if (at != null && policy.isCollision(at.state()))
                    return Result.invalid("body overlaps environment at tick " + i, ticks);
            }
            // Vanilla resolves the vertical clip at the pre-move horizontal position, so the tick
            // that walks off an edge can still be flagged onGround while the body is already in
            // the air. Require support at every grounded sample except that edge-leave tick (the
            // next sample is airborne); the endpoints and resting samples are always checked.
            boolean edgeLeave = i + 1 < samples.size() && !samples.get(i + 1).onGround();
            if (profile.requiresGroundSupport() && s.onGround() && !edgeLeave
                    && !supportModel.isSupported(profile, s.position()))
                return Result.invalid("grounded sample " + i + " lacks ground support", ticks);
            if (i == 0) continue;
            ActionTrajectory.Sample prev = samples.get(i - 1);
            Vector3 delta = s.position().subtract(prev.position());
            Result moved = verifyTranslation(body.box(), prev.position(), delta, i, sweepColliders,
                    broadPhaseOk ? actionColliders : null);
            if (moved != null) return moved;
            ticks++;
        }
        return Result.valid(ticks);
    }

    /**
     * Verifies one tick displacement in the same axis order the dynamics resolves: Y first,
     * then the larger horizontal axis, then the other, each from the box position after the
     * previous axis. Returns null when the tick is clean.
     */
    private Result verifyTranslation(AABB localBox, Vector3 from, Vector3 delta, int tick, List<AABB> scratch,
                                     List<AABB> actionColliders) {
        if (delta.lengthSquared() == 0) return null;
        Vector3 pos = from;
        if (delta.y() != 0) {
            Result r = sweepAxis(localBox, pos, new Vector3(0, delta.y(), 0), tick, "vertical", scratch, actionColliders);
            if (r != null) return r;
            pos = pos.add(0, delta.y(), 0);
        }
        boolean swap = Math.abs(delta.x()) < Math.abs(delta.z());
        if (swap) {
            if (delta.z() != 0) {
                Result r = sweepAxis(localBox, pos, new Vector3(0, 0, delta.z()), tick, "horizontal z", scratch, actionColliders);
                if (r != null) return r;
                pos = pos.add(0, 0, delta.z());
            }
            if (delta.x() != 0) {
                Result r = sweepAxis(localBox, pos, new Vector3(delta.x(), 0, 0), tick, "horizontal x", scratch, actionColliders);
                if (r != null) return r;
            }
        } else {
            if (delta.x() != 0) {
                Result r = sweepAxis(localBox, pos, new Vector3(delta.x(), 0, 0), tick, "horizontal x", scratch, actionColliders);
                if (r != null) return r;
                pos = pos.add(delta.x(), 0, 0);
            }
            if (delta.z() != 0) {
                Result r = sweepAxis(localBox, pos, new Vector3(0, 0, delta.z()), tick, "horizontal z", scratch, actionColliders);
                if (r != null) return r;
            }
        }
        return null;
    }

    private Result sweepAxis(AABB localBox, Vector3 from, Vector3 translation, int tick, String phase,
                             List<AABB> scratch, List<AABB> actionColliders) {
        AABB moving = localBox.translate(from);
        AABB swept = moving.union(moving.translate(translation));
        return sweepAgainstBoxes(swept, localBox, from, translation, tick, phase, scratch, actionColliders);
    }

    private Result sweepAgainstBoxes(AABB swept, AABB localBox, Vector3 from, Vector3 translation,
                                     int tick, String phase, List<AABB> scratch, List<AABB> actionColliders) {
        AABB moving = localBox.translate(from);
        if (actionColliders != null) {
            for (AABB c : actionColliders) {
                if (!c.intersects(swept)) continue;
                SweepResult r = ccd.sweepAabb(moving, translation, c, policy);
                if (!r.supported()) return Result.unsupported("sweep unsupported at tick " + tick + ": " + r.reason(), tick);
                if (r.collides(policy))
                    return Result.invalid(phase + " collision at tick " + tick + " (t=" + r.tContact() + ")", tick);
            }
            return null;
        }
        List<AABB> colliders = scratch;
        colliders.clear();
        String unsupported = JumpDynamics.collectColliders(world, swept, colliders);
        if (unsupported != null) return Result.unsupported(unsupported + " at tick " + tick, tick);
        for (AABB c : colliders) {
            SweepResult r = ccd.sweepAabb(moving, translation, c, policy);
            if (!r.supported()) return Result.unsupported("sweep unsupported at tick " + tick + ": " + r.reason(), tick);
            if (r.collides(policy))
                return Result.invalid(phase + " collision at tick " + tick + " (t=" + r.tContact() + ")", tick);
        }
        return null;
    }

    private static boolean sameVector(Vector3 a, Vector3 b) {
        return Math.abs(a.x() - b.x()) <= 1e-6 && Math.abs(a.y() - b.y()) <= 1e-6
                && Math.abs(a.z() - b.z()) <= 1e-6;
    }

    private static float parseYaw(String s) {
        if (s == null) return 0f;
        try { return Float.parseFloat(s); } catch (NumberFormatException e) { return 0f; }
    }

    private static boolean finite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }
}
