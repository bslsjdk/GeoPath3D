package io.geopath3d.action;

import io.geopath3d.api.MovementMode;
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
    /** PHASE-34: selection-cost penalty for a JUMP (ticks); time axis (ticks) is unchanged. */
    public static final double JUMP_COST_PENALTY = 12.0;
    /** PHASE-34: selection-cost penalty for a FALL: base plus per block dropped. */
    public static final double FALL_COST_BASE = 40.0;
    public static final double FALL_COST_PER_BLOCK = 12.0;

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
    private final EnvironmentMotionQuery environment;
    private final io.geopath3d.movement.SupportModel supportModel;
    /**
     * PHASE-38 step 3b: trajectory samples are recorded as raw doubles and only materialised
     * into {@link ActionTrajectory.Sample} objects when a candidate finishes successfully, so a
     * rejected candidate allocates no sample objects. Generator instances are single-threaded.
     */
    private double[] traj = new double[10 * 32];
    private int trajCount;
    /**
     * PHASE-38: per-generator support cache. The same position is queried repeatedly (every
     * candidate of a state asks for start support; the same target is asked by several
     * neighbouring states). Results are pure functions of the immutable snapshot and profile,
     * so caching them removes a large amount of allocation from the hot planning path.
     */
    private final Map<Vector3, Boolean> supportCache = new java.util.HashMap<>();
    private ActionStats stats;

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
        if (profile.requireEnvironmentParameters() && profile.environmentQuery() == null)
            throw new IllegalArgumentException("profile requires environment parameters but has no environment query");
        this.environment = profile.environmentQuery() != null
                ? profile.environmentQuery() : EnvironmentMotionQuery.constant(profile.motion());
        this.supportModel = new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
    }

    public EnvironmentMotionQuery environment() { return environment; }
    /** PHASE-22: per-request cost counters (optional). */
    public void setStats(ActionStats stats) { this.stats = stats; }

    /**
     * Generates the best macro action from {@code from} to {@code to}. Ground moves are tried
     * first; when they fail and {@code allowJump} is true, a jump is tried. A jump/fall landing
     * may be within {@link #LANDING_TOLERANCE} of the target.
     */
    public Result generate(Vector3 from, Vector3 to, boolean allowJump) {
        return generate(from, to, allowJump, MovementMode.WALK);
    }

    /**
     * PHASE-40: generates an action in the given movement mode. WALK is the default and behaves
     * exactly like the 3-argument overload; SPRINT applies the sprint ground speed factor (and
     * the sprint-jump boost when jumping); SNEAK applies the sneak ground speed factor and the
     * edge back-off. Other modes (SWIM/CLIMB/...) are rejected explicitly.
     */
    public Result generate(Vector3 from, Vector3 to, boolean allowJump, MovementMode mode) {
        if (from == null || to == null) return Result.reject("positions required");
        if (mode == null) throw new IllegalArgumentException("movement mode required");
        if (mode != MovementMode.WALK && mode != MovementMode.SPRINT && mode != MovementMode.SNEAK)
            return Result.reject("unsupported movement mode: " + mode);
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        double dy = to.y() - from.y();
        if (horizontal < 1e-9 && Math.abs(dy) < 1e-9) return Result.reject("zero-length move");
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        boolean canGround = dy <= motion.stepHeight() + 1e-9;
        boolean wantJump = allowJump && dy >= -0.2 && dy <= 1.35;
        // PHASE-35: the start-support and target-support predicates depend only on the pair of
        // positions, not on which macro is attempted. Evaluate them once instead of repeating
        // the (index-backed) support query inside walk() and again inside jump().
        boolean startSupport = !profile.requiresGroundSupport() || supported(from);
        boolean targetSupport = true;
        if ((canGround || wantJump) && ActionOptimization.candidateFilterEnabled())
            targetSupport = hasTargetSupport(to, horizontal);
        Result ground = canGround ? walk(from, to, yaw, horizontal, false, startSupport, targetSupport, mode)
                : Result.reject("target above step height");
        if (ground.ok()) return ground;
        if (wantJump) {
            Result jump = jump(from, to, yaw, horizontal, startSupport, targetSupport, mode);
            if (jump.ok()) return jump;
            if (!ground.ok() && !jump.ok()) return Result.reject("no action: ground=" + ground.reason() + "; jump=" + jump.reason());
        }
        return ground.ok() ? ground : Result.reject("no action: " + ground.reason());
    }

    /** Generates a jump action regardless of whether a ground move would work. */
    public Result generateJump(Vector3 from, Vector3 to) {
        return generateJump(from, to, MovementMode.WALK);
    }

    /** PHASE-40: jump action in the given mode (SPRINT jump gets the sprint-jump boost). */
    public Result generateJump(Vector3 from, Vector3 to, MovementMode mode) {
        if (mode == null) throw new IllegalArgumentException("movement mode required");
        if (mode != MovementMode.WALK && mode != MovementMode.SPRINT && mode != MovementMode.SNEAK)
            return Result.reject("unsupported movement mode: " + mode);
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        boolean startSupport = !profile.requiresGroundSupport() || supported(from);
        boolean targetSupport = !ActionOptimization.candidateFilterEnabled() || hasTargetSupport(to, horizontal);
        return jump(from, to, yaw, horizontal, startSupport, targetSupport, mode);
    }

    /** Generates a fall action (walk off an edge or drop straight down). */
    public Result generateFall(Vector3 from, Vector3 to) {
        double dx = to.x() - from.x(), dz = to.z() - from.z();
        double horizontal = Math.hypot(dx, dz);
        float yaw = horizontal < 1e-9 ? 0f : (float) Math.toDegrees(Math.atan2(-dx, dz));
        boolean startSupport = !profile.requiresGroundSupport() || supported(from);
        return walk(from, to, yaw, horizontal, true, startSupport, true, MovementMode.WALK);
    }

    private Result walk(Vector3 from, Vector3 to, float yaw, double horizontal, boolean forceFall,
                        boolean startSupport, boolean targetSupport, MovementMode mode) {
        if (stats != null) { if (forceFall) stats.incFall(); else stats.incWalk(); }
        if (!startSupport)
            return Result.reject("start lacks ground support");
        // PHASE-22 candidate filter: a ground move must have real ground support near the target
        // (existing support surfaces, unknown regions never count as safe). This skips the
        // full per-tick simulation for candidates that can never become a valid action end.
        if (!forceFall && ActionOptimization.candidateFilterEnabled() && !targetSupport) {
            if (stats != null) stats.incCandidateFiltered();
            return Result.reject("no support surface at target");
        }
        double px = from.x(), py = from.y(), pz = from.z();
        double rvy0 = -motion.gravity() * motion.verticalDrag() * motion.velocityMultiplier();
        double vx = 0.0, vy = rvy0, vz = 0.0;
        boolean onGround = true;
        trajCount = 0;
        recordSample(px, py, pz, vx, vy, vz, 0.0, 0.0, false, true);
        boolean steppedUp = false, dropped = false;
        // PHASE-34: largest single drop along the trajectory (grounded -> airborne -> grounded).
        // The STEP_DOWN vs FALL classification must use the real per-drop height, not the total
        // dy: walking down three 0.5 slabs is a STEP_DOWN chain (total dy 1.5), not a fall.
        double maxDrop = 0.0, lastGroundY = from.y();
        boolean wasOnGround = true;
        int stalled = 0;
        double prevDist = Double.MAX_VALUE;
        double ux = dxUnit(from, to, true), uz = dxUnit(from, to, false);
        boolean sprinting = mode == MovementMode.SPRINT;
        boolean sneaking = mode == MovementMode.SNEAK;
        double modeFactor = sneaking ? motion.sneakGroundSpeedFactor()
                : (sprinting ? motion.sprintGroundSpeedFactor() : 1.0);
        double groundInput = motion.effectiveGroundSpeed() * modeFactor * motion.inputScale();
        for (int t = 1; t <= maxTicks; t++) {
            double remAlong = (to.x() - px) * ux + (to.z() - pz) * uz;
            double vAlong = vx * ux + vz * uz;
            double forward;
            if (horizontal < 1e-9) {
                forward = 0.0;
            } else if (!onGround) {
                // airborne (walked off an edge / falling): keep steering toward the target
                forward = remAlong > 0 ? 1.0 : 0.0;
            } else {
                double q = motion.groundFriction();
                // predicted coasting distance with no further input from the current velocity
                double coast = vAlong > 0 ? vAlong / (1.0 - q) : 0.0;
                if (Math.abs(vAlong) < motion.velocityZeroThreshold()) {
                    forward = remAlong > tolerance ? 1.0 : 0.0;
                } else if (remAlong <= coast) {
                    // stopping distance covers the remaining distance: release input now;
                    // reverse only if even the pure coast would carry past the tolerance window
                    double afterCoast = remAlong - coast;
                    forward = (vAlong > 0 && afterCoast < -tolerance) ? -1.0 : 0.0;
                } else {
                    // would forward input now still leave enough room to brake? Predict the
                    // post-input velocity and its stopping distance.
                    double vNext = vAlong + groundInput;
                    double stopAfter = vNext > 0 ? vNext / (1.0 - q) : 0.0;
                    double remAfter = remAlong - vNext;
                    forward = remAfter > stopAfter ? 1.0 : 0.0;
                }
            }
            long tSim0 = System.nanoTime();
            JumpDynamics.FastStep r = JumpDynamics.stepFast(motion, world, body,
                    px, py, pz, vx, vy, vz, onGround, yaw, sprinting, sneaking, forward, 0.0, false, environment);
            if (stats != null) { stats.addSimTicks(1); stats.addSimulationNanos(System.nanoTime() - tSim0); }
            if (!r.ok) return Result.reject("walk step unsupported: " + r.reason);
            if (r.steppedUp) steppedUp = true;
            px = r.px; py = r.py; pz = r.pz;
            vx = r.vx; vy = r.vy; vz = r.vz;
            onGround = r.onGround;
            recordSample(px, py, pz, vx, vy, vz, forward, 0.0, false, onGround);
            if (!onGround) dropped = true;
            if (onGround) {
                if (!wasOnGround) maxDrop = Math.max(maxDrop, lastGroundY - py);
                lastGroundY = py;
            }
            wasOnGround = onGround;
            double targetDist = Math.hypot(to.x() - px, to.z() - pz);
            double dy = py - to.y();
            if (onGround && Math.abs(dy) <= 0.1) {
                boolean falling = dropped || forceFall;
                double tol = falling ? LANDING_TOLERANCE : tolerance;
                boolean atRest = Math.abs(vx) < 1e-9 && Math.abs(vz) < 1e-9;
                if (atRest && targetDist <= tol) {
                    return finish(from, px, py, pz, yaw, false, steppedUp, onGround, vx, vy, vz, maxDrop, mode);
                }
                if (atRest && targetDist > tol) {
                    // stopped short: keep walking toward the target from rest
                }
                if (targetDist > tol + Math.max(1.0, horizontal * 0.5) + 0.5 && remAlong < -tol) {
                    return Result.reject("overshot target by " + (-remAlong));
                }
            }
            double dist = Math.hypot(to.x() - px, to.z() - pz);
            if (onGround) {
                boolean atRest = Math.abs(vx) < 1e-9 && Math.abs(vz) < 1e-9;
                if (atRest && targetDist > tolerance) {
                    // stopped short of the target: not blocked, just start walking again
                    stalled = 0;
                } else if (dist > prevDist - 1e-6) stalled++; else stalled = 0;
                if (stalled >= 6 && atRest) return Result.reject("blocked before reaching target");
                if (stalled >= 40) return Result.reject("blocked before reaching target");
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

    private Result jump(Vector3 from, Vector3 to, float yaw, double horizontal,
                        boolean startSupport, boolean targetSupport, MovementMode mode) {
        if (stats != null) stats.incJump();
        if (!startSupport)
            return Result.reject("start lacks ground support");
        if (ActionOptimization.candidateFilterEnabled() && !targetSupport) {
            if (stats != null) stats.incCandidateFiltered();
            return Result.reject("no support surface at target");
        }
        double px = from.x(), py = from.y(), pz = from.z();
        double rvy0 = -motion.gravity() * motion.verticalDrag() * motion.velocityMultiplier();
        double vx = 0.0, vy = rvy0, vz = 0.0;
        boolean onGround = true;
        trajCount = 0;
        recordSample(px, py, pz, vx, vy, vz, 0.0, 0.0, false, true);
        boolean leftGround = false;
        double ux = dxUnit(from, to, true), uz = dxUnit(from, to, false);
        boolean sprinting = mode == MovementMode.SPRINT;
        boolean sneaking = mode == MovementMode.SNEAK;
        double modeFactor = sneaking ? motion.sneakGroundSpeedFactor()
                : (sprinting ? motion.sprintGroundSpeedFactor() : 1.0);
        double groundInput = motion.effectiveGroundSpeed() * modeFactor * motion.inputScale();
        boolean landed = false;
        for (int t = 1; t <= maxTicks; t++) {
            double forward;
            if (!landed) {
                forward = horizontal < 1e-9 ? 0.0 : 1.0;
            } else {
                // after landing, brake the horizontal inertia to a real rest
                double remAlong = (to.x() - px) * ux + (to.z() - pz) * uz;
                double vAlong = vx * ux + vz * uz;
                double q = motion.groundFriction();
                double coast = vAlong > 0 ? vAlong / (1.0 - q) : 0.0;
                if (Math.abs(vAlong) < motion.velocityZeroThreshold()) {
                    forward = remAlong > LANDING_TOLERANCE ? 1.0 : 0.0;
                } else if (remAlong <= 0.0 || remAlong <= coast) {
                    double afterCoast = remAlong - vAlong;
                    forward = (vAlong > 0 && afterCoast < -LANDING_TOLERANCE) ? -1.0 : 0.0;
                } else {
                    double vNext = vAlong + groundInput;
                    double stopAfter = vNext > 0 ? vNext / (1.0 - q) : 0.0;
                    forward = (remAlong - vNext) > stopAfter ? 1.0 : 0.0;
                }
            }
            boolean jumping = t == 1;
            long tSim0 = System.nanoTime();
            JumpDynamics.FastStep r = JumpDynamics.stepFast(motion, world, body,
                    px, py, pz, vx, vy, vz, onGround, yaw, sprinting, sneaking, forward, 0.0, jumping, environment);
            if (stats != null) { stats.addSimTicks(1); stats.addSimulationNanos(System.nanoTime() - tSim0); }
            if (!r.ok) return Result.reject("jump step unsupported: " + r.reason);
            px = r.px; py = r.py; pz = r.pz;
            vx = r.vx; vy = r.vy; vz = r.vz;
            onGround = r.onGround;
            if (!onGround) leftGround = true;
            recordSample(px, py, pz, vx, vy, vz, forward, 0.0, jumping, onGround);
            if (leftGround && onGround && !landed) {
                landed = true;
                double dist = Math.hypot(to.x() - px, to.z() - pz);
                if (Math.abs(py - to.y()) > 0.12)
                    return Result.reject("landed at wrong height");
                if (dist > LANDING_TOLERANCE + 2.0)
                    return Result.reject("landed " + dist + " away from target");
            }
            if (landed && onGround) {
                double dist = Math.hypot(to.x() - px, to.z() - pz);
                double dy = py - to.y();
                boolean atRest = Math.abs(vx) < 1e-9 && Math.abs(vz) < 1e-9;
                if (atRest) {
                    if (dist <= LANDING_TOLERANCE && Math.abs(dy) <= 0.12)
                        return finish(from, px, py, pz, yaw, true, false, onGround, vx, vy, vz,
                                Math.max(0.0, from.y() - py), mode);
                    if (dist > LANDING_TOLERANCE)
                        return Result.reject("cannot stop within " + LANDING_TOLERANCE + " of target (dist=" + dist + ")");
                    if (Math.abs(dy) > 0.12)
                        return Result.reject("landed at wrong height");
                }
            }
        }
        return Result.reject("jump did not land within " + maxTicks + " ticks");
    }

    /** Records one trajectory row (10 doubles) in the per-generator buffer. */
    private void recordSample(double px, double py, double pz, double vx, double vy, double vz,
                              double forward, double sideways, boolean jumping, boolean onGround) {
        int i = trajCount * 10;
        if (i + 10 > traj.length) traj = java.util.Arrays.copyOf(traj, traj.length * 2);
        traj[i] = px; traj[i + 1] = py; traj[i + 2] = pz;
        traj[i + 3] = vx; traj[i + 4] = vy; traj[i + 5] = vz;
        traj[i + 6] = forward; traj[i + 7] = sideways;
        traj[i + 8] = jumping ? 1.0 : 0.0;
        traj[i + 9] = onGround ? 1.0 : 0.0;
        trajCount++;
    }

    private Result finish(Vector3 from, double ex, double ey, double ez, float yaw,
                          boolean jump, boolean stepped, boolean onGround,
                          double endVx, double endVy, double endVz, double maxSingleDrop, MovementMode mode) {
        if (!onGround) return Result.reject("action does not end on ground");
        if (Math.abs(endVx) >= motion.velocityZeroThreshold()
                || Math.abs(endVz) >= motion.velocityZeroThreshold())
            return Result.reject("action does not end at horizontal rest");
        Vector3 end = new Vector3(ex, ey, ez);
        if (profile.requiresGroundSupport() && !supported(end))
            return Result.reject("end lacks ground support");
        int ticks = trajCount - 1;
        if (ticks <= 0) return Result.reject("no ticks");
        double dy = end.y() - from.y();
        ActionKind kind;
        if (jump) kind = ActionKind.JUMP;
        else if (stepped || dy > 1e-6) kind = ActionKind.STEP_UP;
        else if (dy < -1e-6) kind = maxSingleDrop <= motion.stepHeight() + 1e-9 ? ActionKind.STEP_DOWN : ActionKind.FALL;
        else kind = ActionKind.WALK;
        // PHASE-34: selection cost is ticks PLUS a risk/composure penalty for JUMP and FALL.
        double cost = ticks;
        if (kind == ActionKind.JUMP) cost += JUMP_COST_PENALTY;
        else if (kind == ActionKind.FALL) {
            double drop = Math.max(0.0, from.y() - end.y());
            cost += FALL_COST_BASE + FALL_COST_PER_BLOCK * drop;
        }
        // Materialise the recorded trajectory only now: rejected candidates never allocate samples.
        List<ActionTrajectory.Sample> samples = new ArrayList<>(trajCount);
        // PHASE-43: most ticks of an action share the same control input; reuse one immutable
        // Control record for consecutive equal (forward, sideways, jumping) values.
        ActionTrajectory.Control lastControl = null;
        double lastForward = 0, lastSideways = 0;
        boolean lastJumping = false;
        for (int i = 0; i < trajCount; i++) {
            int o = i * 10;
            double cf = traj[o + 6], cs = traj[o + 7];
            boolean cj = traj[o + 8] != 0.0;
            if (lastControl == null || cf != lastForward || cs != lastSideways || cj != lastJumping) {
                lastControl = new ActionTrajectory.Control(cf, cs, cj);
                lastForward = cf; lastSideways = cs; lastJumping = cj;
            }
            samples.add(new ActionTrajectory.Sample(i,
                    new Vector3(traj[o], traj[o + 1], traj[o + 2]),
                    new Vector3(traj[o + 3], traj[o + 4], traj[o + 5]),
                    traj[o + 9] != 0.0, lastControl));
        }
        // PHASE-43: pass an immutable map so Action's Map.copyOf returns the same instance
        // (no LinkedHashMap + defensive copy per action).
        String yawS = Float.toString(yaw), resS = Double.toString(endVy);
        Map<String, String> params = (mode != null && mode != MovementMode.WALK)
                ? Map.of("yaw", yawS, "residualVy", resS, "kind", kind.name(), "mode", mode.name())
                : Map.of("yaw", yawS, "residualVy", resS, "kind", kind.name());
        Vector3 initial = samples.get(0).velocity();
        Vector3 terminal = samples.get(samples.size() - 1).velocity();
        Action action = new Action(kind, from, end, ticks, initial, terminal,
                MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(samples),
                params, cost);
        long tVer0 = System.nanoTime();
        ActionTrajectoryVerifier.Result vr = verifier.verify(action);
        if (stats != null) { stats.addVerificationNanos(System.nanoTime() - tVer0); stats.addVerifyTicks(vr.ticksChecked()); }
        if (vr.status() == ActionTrajectoryVerifier.Status.UNSUPPORTED)
            return Result.reject("verifier unsupported: " + vr.reason());
        if (!vr.valid()) return Result.reject("verifier rejected: " + vr.reason());
        return new Result(action, "");
    }

    private boolean supported(Vector3 pos) {
        Boolean cached = supportCache.get(pos);
        if (cached != null) return cached;
        boolean ok = supportModel.isSupported(profile, pos);
        supportCache.put(pos, ok);
        return ok;
    }

    /**
     * PHASE-22 candidate filter: no valid action end can exist without a real support surface
     * near the requested target. Stage 1 (cheap broad phase): query the snapshot's existing
     * support-surface index for a surface whose top is within the action's arrival height
     * tolerance and whose bounds overlap the target footprint+tolerance. Stage 2 (precise): when
     * such a surface exists, check the existing SupportModel at a small grid of points within
     * the horizontal/vertical arrival tolerance. Unknown regions have no support surface and
     * never pass. The filter can only skip candidates that cannot become a valid action.
     */
    private boolean hasTargetSupport(Vector3 to, double horizontal) {
        Boolean cached = supportCache.get(to);
        if (cached != null) return cached;
        boolean result = computeTargetSupport(to, horizontal);
        supportCache.put(to, result);
        return result;
    }

    private boolean computeTargetSupport(Vector3 to, double horizontal) {
        if (supportModel.isSupported(profile, to)) return true;
        io.geopath3d.environment.EnvironmentSnapshot snap = world.snapshot();
        io.geopath3d.movement.SupportSurfaceIndex index = snap.supportIndex(
                () -> io.geopath3d.movement.SupportSurfaceIndex.build(
                        io.geopath3d.movement.SupportModel.deriveSurfaces(snap)));
        double tol = horizontal < 1e-9 ? 0.0 : Math.max(tolerance, LANDING_TOLERANCE);
        double halfW = profile.shape().worldBounds(io.geopath3d.math.Transform3D.IDENTITY).sizeX() / 2.0;
        double h = 0.12 + 1e-3;
        AABB region = AABB.of(to.x() - tol - halfW, to.y() - h, to.z() - tol - halfW,
                to.x() + tol + halfW, to.y() + h, to.z() + tol + halfW);
        java.util.List<io.geopath3d.support.SupportSurface> near = index.query(region);
        boolean broad = false;
        for (io.geopath3d.support.SupportSurface s : near) {
            double top = s.bounds().maxY();
            if (top >= to.y() - 0.12 - 1e-3 && top <= to.y() + 0.12 + 1e-3) { broad = true; break; }
        }
        if (!broad) return false;
        // PHASE-38: probe the 5x5x3 arrival grid with primitive coordinates (no Vector3/array
        // allocation per point).
        for (int iy = 0; iy < PROBE_DY.length; iy++) {
            double py = to.y() + PROBE_DY[iy];
            for (int ix = 0; ix < 5; ix++) {
                double px = to.x() + tol * PROBE_OFFSET_SCALE[ix];
                for (int iz = 0; iz < 5; iz++) {
                    double pz = to.z() + tol * PROBE_OFFSET_SCALE[iz];
                    if (supportModel.isSupported(profile, px, py, pz)) return true;
                }
            }
        }
        return false;
    }

    private static final double[] PROBE_DY = {-0.12, 0.0, 0.12};
    private static final double[] PROBE_OFFSET_SCALE = {-1.0, -0.5, 0.0, 0.5, 1.0};

    /** Approximate steady-state walking speed for cost estimates. */
    public double steadySpeed() {
        return motion.effectiveGroundSpeed() * motion.inputScale() / (1.0 - motion.groundFriction());
    }
}
