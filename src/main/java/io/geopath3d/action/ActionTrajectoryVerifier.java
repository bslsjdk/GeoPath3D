package io.geopath3d.action;

import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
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

    // PHASE-38 allocation: per-verifier scratch buffers (verifier instances are single-threaded).
    private final List<AABB> sweepColliders = new ArrayList<>();
    private final JumpDynamics.ColliderBuffer actionColliders = new JumpDynamics.ColliderBuffer();
    private final double[] sweepOut = new double[2];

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
        // the generator and does not trust the stored positions. PHASE-38 step 3b: the replay
        // runs on the allocation-free step path (primitive state only).
        MotionParameters motion = profile.motion();
        EnvironmentMotionQuery environment = profile.environmentQuery() != null
                ? profile.environmentQuery() : EnvironmentMotionQuery.constant(motion);
        float yaw = parseYaw(action.params().get("yaw"));
        String modeParam = action.params().get("mode");
        boolean sprinting = false, sneaking = false;
        if (modeParam != null) {
            if ("SPRINT".equals(modeParam)) sprinting = true;
            else if ("SNEAK".equals(modeParam)) sneaking = true;
            else if (!"WALK".equals(modeParam))
                return Result.invalid("unknown movement mode: " + modeParam, 0);
        }
        ActionTrajectory.Sample first = samples.get(0);
        double px = first.position().x(), py = first.position().y(), pz = first.position().z();
        double vx = first.velocity().x(), vy = first.velocity().y(), vz = first.velocity().z();
        boolean onGround = first.onGround();
        for (int i = 1; i < samples.size(); i++) {
            ActionTrajectory.Control c = samples.get(i).control();
            if (c.jumping() && i != 1)
                return Result.invalid("jump input is only allowed on tick 1, found at tick " + i, 0);
            JumpDynamics.FastStep sr = JumpDynamics.stepFast(motion, world, shape,
                    px, py, pz, vx, vy, vz, onGround, yaw, sprinting, sneaking,
                    c.forward(), c.sideways(), c.jumping(), environment);
            if (!sr.ok) return Result.unsupported("replay unsupported at tick " + i + ": " + sr.reason, 0);
            px = sr.px; py = sr.py; pz = sr.pz;
            vx = sr.vx; vy = sr.vy; vz = sr.vz;
            onGround = sr.onGround;
            ActionTrajectory.Sample actual = samples.get(i);
            if (!sameVector(px, py, pz, actual.position())
                    || !sameVector(vx, vy, vz, actual.velocity())
                    || onGround != actual.onGround())
                return Result.invalid("tick " + i + " does not match replayed dynamics: control=" + c
                        + " replay=(" + px + ", " + py + ", " + pz + ") v=(" + vx + ", " + vy + ", " + vz
                        + ") onGround=" + onGround + " sample=" + actual, 0);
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
        AABB local = body.box();
        double lMinX = local.minX(), lMinY = local.minY(), lMinZ = local.minZ();
        double lMaxX = local.maxX(), lMaxY = local.maxY(), lMaxZ = local.maxZ();
        double aMinX = Double.POSITIVE_INFINITY, aMinY = Double.POSITIVE_INFINITY, aMinZ = Double.POSITIVE_INFINITY;
        double aMaxX = Double.NEGATIVE_INFINITY, aMaxY = Double.NEGATIVE_INFINITY, aMaxZ = Double.NEGATIVE_INFINITY;
        for (ActionTrajectory.Sample s : samples) {
            double x = s.position().x(), y = s.position().y(), z = s.position().z();
            aMinX = Math.min(aMinX, lMinX + x); aMinY = Math.min(aMinY, lMinY + y); aMinZ = Math.min(aMinZ, lMinZ + z);
            aMaxX = Math.max(aMaxX, lMaxX + x); aMaxY = Math.max(aMaxY, lMaxY + y); aMaxZ = Math.max(aMaxZ, lMaxZ + z);
        }
        actionColliders.clear();
        boolean broadPhaseOk = JumpDynamics.collectCollidersFast(world,
                aMinX, aMinY, aMinZ, aMaxX, aMaxY, aMaxZ, actionColliders) == null;
        double lenBody = Math.sqrt((lMaxX - lMinX) * (lMaxX - lMinX)
                + (lMaxY - lMinY) * (lMaxY - lMinY) + (lMaxZ - lMinZ) * (lMaxZ - lMinZ));
        double tolLen = world.detector().tolerance().absoluteLengthTolerance();
        double tolRel = world.detector().tolerance().relativeTolerance();
        boolean touchingCollides = policy == ContactPolicy.TOUCHING_IS_COLLISION;
        for (int i = 0; i < samples.size(); i++) {
            ActionTrajectory.Sample s = samples.get(i);
            if (s.tick() != i) return Result.invalid("non-contiguous tick " + s.tick() + " at index " + i, ticks);
            if (!finite(s.position()) || !finite(s.velocity()))
                return Result.invalid("non-finite sample at tick " + i, ticks);
            // static body overlap at the sample (excluding touching under ALLOW_TOUCHING)
            if (broadPhaseOk) {
                double sx = s.position().x(), sy = s.position().y(), sz = s.position().z();
                double bMinX = lMinX + sx, bMinY = lMinY + sy, bMinZ = lMinZ + sz;
                double bMaxX = lMaxX + sx, bMaxY = lMaxY + sy, bMaxZ = lMaxZ + sz;
                double[] cb = actionColliders.boxes;
                for (int ci = 0; ci < actionColliders.count; ci++) {
                    int o = ci * 6;
                    double dx = Math.max(bMinX - cb[o + 3], cb[o] - bMaxX);
                    double dy = Math.max(bMinY - cb[o + 4], cb[o + 1] - bMaxY);
                    double dz = Math.max(bMinZ - cb[o + 5], cb[o + 2] - bMaxZ);
                    if (dx > 0 || dy > 0 || dz > 0) continue; // boxes do not intersect
                    double pen = -Math.max(dx, Math.max(dy, dz));
                    double lenC = Math.sqrt((cb[o + 3] - cb[o]) * (cb[o + 3] - cb[o])
                            + (cb[o + 4] - cb[o + 1]) * (cb[o + 4] - cb[o + 1])
                            + (cb[o + 5] - cb[o + 2]) * (cb[o + 5] - cb[o + 2]));
                    double scale = Math.max(Math.max(lenBody, lenC), 1.0);
                    double eps = tolLen + tolRel * Math.abs(scale);
                    if (pen > eps || touchingCollides)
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
            double dx = s.position().x() - prev.position().x();
            double dy = s.position().y() - prev.position().y();
            double dz = s.position().z() - prev.position().z();
            Result moved = verifyTranslation(local, prev.position().x(), prev.position().y(), prev.position().z(),
                    dx, dy, dz, i, sweepColliders, broadPhaseOk ? actionColliders : null);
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
    private Result verifyTranslation(AABB localBox, double fx, double fy, double fz,
                                     double dx, double dy, double dz, int tick, List<AABB> scratch,
                                     JumpDynamics.ColliderBuffer actionColliders) {
        if (dx * dx + dy * dy + dz * dz == 0) return null;
        double px = fx, py = fy, pz = fz;
        if (dy != 0) {
            Result r = sweepAxis(localBox, px, py, pz, 0, dy, 0, tick, "vertical", scratch, actionColliders);
            if (r != null) return r;
            py += dy;
        }
        boolean swap = Math.abs(dx) < Math.abs(dz);
        if (swap) {
            if (dz != 0) {
                Result r = sweepAxis(localBox, px, py, pz, 0, 0, dz, tick, "horizontal z", scratch, actionColliders);
                if (r != null) return r;
                pz += dz;
            }
            if (dx != 0) {
                Result r = sweepAxis(localBox, px, py, pz, dx, 0, 0, tick, "horizontal x", scratch, actionColliders);
                if (r != null) return r;
            }
        } else {
            if (dx != 0) {
                Result r = sweepAxis(localBox, px, py, pz, dx, 0, 0, tick, "horizontal x", scratch, actionColliders);
                if (r != null) return r;
                px += dx;
            }
            if (dz != 0) {
                Result r = sweepAxis(localBox, px, py, pz, 0, 0, dz, tick, "horizontal z", scratch, actionColliders);
                if (r != null) return r;
            }
        }
        return null;
    }

    private Result sweepAxis(AABB localBox, double fx, double fy, double fz,
                             double tx, double ty, double tz, int tick, String phase,
                             List<AABB> scratch, JumpDynamics.ColliderBuffer actionColliders) {
        double minX = localBox.minX() + fx, minY = localBox.minY() + fy, minZ = localBox.minZ() + fz;
        double maxX = localBox.maxX() + fx, maxY = localBox.maxY() + fy, maxZ = localBox.maxZ() + fz;
        // swept = moving.union(moving.translate(translation))
        double movedMinX = minX + tx, movedMinY = minY + ty, movedMinZ = minZ + tz;
        double movedMaxX = maxX + tx, movedMaxY = maxY + ty, movedMaxZ = maxZ + tz;
        double sMinX = Math.min(minX, movedMinX), sMinY = Math.min(minY, movedMinY), sMinZ = Math.min(minZ, movedMinZ);
        double sMaxX = Math.max(maxX, movedMaxX), sMaxY = Math.max(maxY, movedMaxY), sMaxZ = Math.max(maxZ, movedMaxZ);
        if (actionColliders != null) {
            double[] cb = actionColliders.boxes;
            for (int ci = 0; ci < actionColliders.count; ci++) {
                int o = ci * 6;
                // c.intersects(swept)
                if (!(cb[o] <= sMaxX && cb[o + 3] >= sMinX
                        && cb[o + 1] <= sMaxY && cb[o + 4] >= sMinY
                        && cb[o + 2] <= sMaxZ && cb[o + 5] >= sMinZ)) continue;
                int code = ccd.sweepAabbFast(minX, minY, minZ, maxX, maxY, maxZ,
                        tx, ty, tz, cb[o], cb[o + 1], cb[o + 2], cb[o + 3], cb[o + 4], cb[o + 5],
                        policy, sweepOut);
                Result r = sweepResult(code, tick, phase);
                if (r != null) return r;
            }
            return null;
        }
        List<AABB> colliders = scratch;
        colliders.clear();
        String unsupported = JumpDynamics.collectColliders(world,
                AABB.of(sMinX, sMinY, sMinZ, sMaxX, sMaxY, sMaxZ), colliders);
        if (unsupported != null) return Result.unsupported(unsupported + " at tick " + tick, tick);
        for (AABB c : colliders) {
            int code = ccd.sweepAabbFast(minX, minY, minZ, maxX, maxY, maxZ,
                    tx, ty, tz, c.minX(), c.minY(), c.minZ(), c.maxX(), c.maxY(), c.maxZ(),
                    policy, sweepOut);
            Result r = sweepResult(code, tick, phase);
            if (r != null) return r;
        }
        return null;
    }

    private Result sweepResult(int code, int tick, String phase) {
        if (code == ContinuousCollisionDetector.SWEEP_NO_HIT) return null;
        if (code == ContinuousCollisionDetector.SWEEP_COLLIDES)
            return Result.invalid(phase + " collision at tick " + tick + " (t=" + sweepOut[0] + ")", tick);
        if (code == ContinuousCollisionDetector.SWEEP_UNSUPPORTED) {
            int sub = (int) sweepOut[1];
            String reason = switch (sub) {
                case 1 -> "undefined tangent normal";
                case 2 -> "tangent normal has no reliable direction";
                case 3 -> "translation magnitude overflows";
                default -> "tangent direction numerically ambiguous";
            };
            return Result.unsupported("sweep unsupported at tick " + tick + ": " + reason, tick);
        }
        return null;
    }

    private static boolean sameVector(double x, double y, double z, Vector3 b) {
        return Math.abs(x - b.x()) <= 1e-6 && Math.abs(y - b.y()) <= 1e-6
                && Math.abs(z - b.z()) <= 1e-6;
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
