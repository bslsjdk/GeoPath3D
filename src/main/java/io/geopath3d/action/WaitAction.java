package io.geopath3d.action;

import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.motion.MotionState;
import io.geopath3d.movement.MovementProfile;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-27: builds a REAL executable WAIT action macro at a grounded rest position.
 *
 * The macro is simulated with the same per-tick dynamics as every other action, using zero
 * input for the whole duration, so it is verified by the same {@link ActionTrajectoryVerifier}:
 *  - every sample is on the ground at the same position (zero displacement);
 *  - every sample carries Control.NONE (forward=0, sideways=0, jumping=false);
 *  - the start and end are grounded rest macro boundaries with the resting residual velocity.
 *
 * The executor applies exactly these zero controls for the action's ticks and re-validates the
 * dynamic environment every tick while waiting.
 */
public final class WaitAction {
    private WaitAction() { }

    /**
     * Builds a WAIT action of {@code ticks} ticks at {@code position}. Rejects (returns null)
     * when the position lacks ground support, the dynamics cannot stay at rest, or the macro
     * fails verification (e.g. body overlaps the environment).
     */
    public static Action build(MovementProfile profile, CollisionWorld world, io.geopath3d.math.Vector3 position,
                               int ticks) {
        if (profile == null || world == null || position == null || ticks <= 0) return null;
        if (profile.motion() == null) return null;
        if (!(profile.collisionShape() instanceof BoxShape)) return null;
        if (profile.requiresGroundSupport()) {
            io.geopath3d.movement.SupportModel support =
                    new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
            if (!support.isSupported(profile, position)) return null;
        }
        // start at rest: grounded, zero horizontal velocity, residual vertical velocity
        io.geopath3d.math.Vector3 rest = JumpDynamics.restVelocity(profile.motion());
        JumpDynamics.State start = new JumpDynamics.State(position, rest, true, 0f, false);
        ActionTrajectory.Sample first = new ActionTrajectory.Sample(0, position, rest, true,
                ActionTrajectory.Control.NONE);
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(first);
        JumpDynamics.State s = start;
        for (int t = 1; t <= ticks; t++) {
            JumpDynamics.StepResult r = JumpDynamics.step(profile.motion(), world, profile.collisionShape(),
                    s, JumpDynamics.TickInput.NONE, ticks);
            if (!r.ok()) return null;
            s = r.state();
            if (!s.onGround()) return null;
            if (s.position().distance(position) > 1e-9) return null;
            samples.add(new ActionTrajectory.Sample(t, s.position(), s.velocity(), true,
                    ActionTrajectory.Control.NONE));
        }
        Map<String, String> params = new LinkedHashMap<>();
        params.put("yaw", "0.0");
        params.put("residualVy", Double.toString(s.velocity().y()));
        params.put("kind", ActionKind.WAIT.name());
        Action action = new Action(ActionKind.WAIT, position, position, ticks,
                samples.get(0).velocity(), samples.get(samples.size() - 1).velocity(),
                MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(samples), params, ticks);
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(world, profile).verify(action);
        return vr.valid() ? action : null;
    }

    /**
     * PHASE-27: builds the WAIT actions for every duration 1..{@code maxTicks} at one position
     * in a SINGLE simulation. The trajectory of a shorter wait is an exact prefix of the longer
     * one (same start state, same zero controls, every tick grounded at the same position), so
     * only the longest macro is verified by {@link ActionTrajectoryVerifier}; each shorter one
     * is a prefix of a verified replay and is therefore valid by construction. This removes the
     * per-(position,ticks) re-simulation that made the time-expanded planner take ~60 s/plan.
     *
     * @return array indexed by duration-1 (length maxTicks); a null entry means that duration
     *         (and every longer one, since the simulation is prefix-closed) is not executable.
     */
    public static Action[] buildPrefixes(MovementProfile profile, CollisionWorld world,
                                         io.geopath3d.math.Vector3 position, int maxTicks) {
        if (profile == null || world == null || position == null || maxTicks <= 0) return null;
        if (profile.motion() == null) return null;
        if (!(profile.collisionShape() instanceof BoxShape)) return null;
        if (profile.requiresGroundSupport()) {
            io.geopath3d.movement.SupportModel support =
                    new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
            if (!support.isSupported(profile, position)) return null;
        }
        io.geopath3d.math.Vector3 rest = JumpDynamics.restVelocity(profile.motion());
        JumpDynamics.State start = new JumpDynamics.State(position, rest, true, 0f, false);
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, position, rest, true, ActionTrajectory.Control.NONE));
        JumpDynamics.State s = start;
        int validUpTo = 0;
        for (int t = 1; t <= maxTicks; t++) {
            JumpDynamics.StepResult r = JumpDynamics.step(profile.motion(), world, profile.collisionShape(),
                    s, JumpDynamics.TickInput.NONE, maxTicks);
            if (!r.ok()) break;
            s = r.state();
            if (!s.onGround()) break;
            if (s.position().distance(position) > 1e-9) break;
            samples.add(new ActionTrajectory.Sample(t, s.position(), s.velocity(), true,
                    ActionTrajectory.Control.NONE));
            validUpTo = t;
        }
        if (validUpTo == 0) return null;
        Action longest = buildFrom(profile, world, position, validUpTo, samples);
        if (longest == null) return null;
        Action[] out = new Action[maxTicks];
        out[validUpTo - 1] = longest;
        for (int k = 1; k < validUpTo; k++) {
            List<ActionTrajectory.Sample> prefix = new ArrayList<>(samples.subList(0, k + 1));
            Action a = new Action(ActionKind.WAIT, position, position, k,
                    prefix.get(0).velocity(), prefix.get(prefix.size() - 1).velocity(),
                    MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(prefix),
                    paramsFor(prefix.get(prefix.size() - 1)), k);
            // Prefix of the verified longest replay: same controls, same states, ends grounded at
            // rest at the same position -> valid without re-simulating.
            out[k - 1] = a;
        }
        return out;
    }

    /**
     * PHASE-38 step 3b: the longest valid WAIT duration (1..maxTicks) at a position, or 0.
     * Same simulation and same acceptance rules as {@link #buildPrefixes} but without
     * materialising any sample/action object (the hot planner only needs the duration to decide
     * whether a wait edge exists; the action is built lazily when the edge enters the open set).
     */
    public static int validTicks(MovementProfile profile, CollisionWorld world,
                                 io.geopath3d.math.Vector3 position, int maxTicks) {
        if (profile == null || world == null || position == null || maxTicks <= 0) return 0;
        if (profile.motion() == null) return 0;
        if (!(profile.collisionShape() instanceof BoxShape)) return 0;
        if (profile.requiresGroundSupport()) {
            io.geopath3d.movement.SupportModel support =
                    new io.geopath3d.movement.SupportModel(world, world.defaultPolicy());
            if (!support.isSupported(profile, position)) return 0;
        }
        // PHASE-38 step 4: static body overlap is checked once. For a body that stays exactly at
        // rest (the usual case) every sample is the same static position, so the verifier's
        // per-sample overlap/support/sweep checks collapse to this single check plus the support
        // check above; the simulation below then covers the grounded/at-rest conditions. If any
        // tick drifts at all (even within 1e-9), fall back to materialising the samples and
        // running the real verifier so the acceptance rule stays identical to buildPrefixes.
        if (world.firstBlocking(profile.collisionShape(),
                io.geopath3d.math.Transform3D.translation(position), world.defaultPolicy()) != null) return 0;
        io.geopath3d.math.Vector3 rest = JumpDynamics.restVelocity(profile.motion());
        EnvironmentMotionQuery env = EnvironmentMotionQuery.constant(profile.motion());
        double px = position.x(), py = position.y(), pz = position.z();
        double vx = rest.x(), vy = rest.y(), vz = rest.z();
        boolean onGround = true;
        int validUpTo = 0;
        boolean exactRest = true;
        for (int t = 1; t <= maxTicks; t++) {
            JumpDynamics.FastStep r = JumpDynamics.stepFast(profile.motion(), world, profile.collisionShape(),
                    px, py, pz, vx, vy, vz, onGround, 0f, false, false, 0.0, 0.0, false, env);
            if (!r.ok) break;
            px = r.px; py = r.py; pz = r.pz;
            vx = r.vx; vy = r.vy; vz = r.vz;
            onGround = r.onGround;
            if (!onGround) break;
            double dx = px - position.x(), dy = py - position.y(), dz = pz - position.z();
            if (Math.sqrt(dx * dx + dy * dy + dz * dz) > 1e-9) break;
            if (Double.compare(px, position.x()) != 0 || Double.compare(py, position.y()) != 0
                    || Double.compare(pz, position.z()) != 0
                    || Double.compare(vx, rest.x()) != 0 || Double.compare(vy, rest.y()) != 0
                    || Double.compare(vz, rest.z()) != 0)
                exactRest = false;
            validUpTo = t;
        }
        if (validUpTo == 0) return 0;
        boolean fastRest = exactRest;
        if (fastRest) {
            // The verifier replays with profile.environmentQuery() (not the constant query used
            // by the WAIT simulation): its surface must be known at the position and its
            // velocity multiplier must be 1.0, otherwise the replay velocity differs from the
            // stored rest velocity. Anything else falls back to the exact verifier path.
            EnvironmentMotionQuery replayEnv = profile.environmentQuery();
            if (replayEnv != null) {
                EnvironmentMotionQuery.Surface at = replayEnv.atFeet(position);
                EnvironmentMotionQuery.Surface vm = replayEnv.velocityMultiplierAt(position);
                if (at == null || !at.known() || vm == null || !vm.known()
                        || vm.velocityMultiplier() != 1.0)
                    fastRest = false;
            }
        }
        if (fastRest) return validUpTo;
        // rare drifting or non-constant-environment case: materialise and verify exactly like buildPrefixes
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, position, rest, true, ActionTrajectory.Control.NONE));
        double qx = position.x(), qy = position.y(), qz = position.z();
        double qvx = rest.x(), qvy = rest.y(), qvz = rest.z();
        boolean qg = true;
        for (int t = 1; t <= validUpTo; t++) {
            JumpDynamics.FastStep r = JumpDynamics.stepFast(profile.motion(), world, profile.collisionShape(),
                    qx, qy, qz, qvx, qvy, qvz, qg, 0f, false, false, 0.0, 0.0, false, env);
            if (!r.ok) return 0;
            qx = r.px; qy = r.py; qz = r.pz;
            qvx = r.vx; qvy = r.vy; qvz = r.vz;
            qg = r.onGround;
            samples.add(new ActionTrajectory.Sample(t, new io.geopath3d.math.Vector3(qx, qy, qz),
                    new io.geopath3d.math.Vector3(qvx, qvy, qvz), true, ActionTrajectory.Control.NONE));
        }
        Action longest = buildFrom(profile, world, position, validUpTo, samples);
        return longest == null ? 0 : validUpTo;
    }

    /**
     * PHASE-38 step 3b: builds the WAIT action of a duration that is already known valid
     * (<= the duration returned by {@link #validTicks} for the same position). Same simulation
     * and same action contents as the prefix entries of {@link #buildPrefixes}, without
     * re-running the verifier or materialising the other durations.
     */
    public static Action buildPrefix(MovementProfile profile, CollisionWorld world,
                                     io.geopath3d.math.Vector3 position, int ticks) {
        if (profile == null || world == null || position == null || ticks <= 0) return null;
        if (profile.motion() == null) return null;
        if (!(profile.collisionShape() instanceof BoxShape)) return null;
        io.geopath3d.math.Vector3 rest = JumpDynamics.restVelocity(profile.motion());
        EnvironmentMotionQuery env = EnvironmentMotionQuery.constant(profile.motion());
        double px = position.x(), py = position.y(), pz = position.z();
        double vx = rest.x(), vy = rest.y(), vz = rest.z();
        boolean onGround = true;
        List<ActionTrajectory.Sample> samples = new ArrayList<>(ticks + 1);
        samples.add(new ActionTrajectory.Sample(0, position, rest, true, ActionTrajectory.Control.NONE));
        for (int t = 1; t <= ticks; t++) {
            JumpDynamics.FastStep r = JumpDynamics.stepFast(profile.motion(), world, profile.collisionShape(),
                    px, py, pz, vx, vy, vz, onGround, 0f, false, false, 0.0, 0.0, false, env);
            if (!r.ok) return null;
            px = r.px; py = r.py; pz = r.pz;
            vx = r.vx; vy = r.vy; vz = r.vz;
            onGround = r.onGround;
            if (!onGround) return null;
            // PHASE-38 step 4: share the immutable position/velocity records with the rest state
            // when the tick stayed bit-identical (the normal at-rest case). Values are identical;
            // only the allocation is removed (a 60-tick wait used to create 120 Vector3s).
            io.geopath3d.math.Vector3 sp = (Double.compare(px, position.x()) == 0
                    && Double.compare(py, position.y()) == 0 && Double.compare(pz, position.z()) == 0)
                    ? position : new io.geopath3d.math.Vector3(px, py, pz);
            io.geopath3d.math.Vector3 sv = (Double.compare(vx, rest.x()) == 0
                    && Double.compare(vy, rest.y()) == 0 && Double.compare(vz, rest.z()) == 0)
                    ? rest : new io.geopath3d.math.Vector3(vx, vy, vz);
            samples.add(new ActionTrajectory.Sample(t, sp, sv, true, ActionTrajectory.Control.NONE));
        }
        return new Action(ActionKind.WAIT, position, position, ticks,
                samples.get(0).velocity(), samples.get(samples.size() - 1).velocity(),
                MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(samples),
                paramsFor(samples.get(samples.size() - 1)), ticks);
    }

    private static java.util.Map<String, String> paramsFor(ActionTrajectory.Sample last) {
        Map<String, String> params = new LinkedHashMap<>();
        params.put("yaw", "0.0");
        params.put("residualVy", Double.toString(last.velocity().y()));
        params.put("kind", ActionKind.WAIT.name());
        return params;
    }

    private static Action buildFrom(MovementProfile profile, CollisionWorld world,
                                    io.geopath3d.math.Vector3 position, int ticks,
                                    List<ActionTrajectory.Sample> samples) {
        List<ActionTrajectory.Sample> copy = new ArrayList<>(samples.subList(0, ticks + 1));
        Map<String, String> params = paramsFor(copy.get(copy.size() - 1));
        Action action = new Action(ActionKind.WAIT, position, position, ticks,
                copy.get(0).velocity(), copy.get(copy.size() - 1).velocity(),
                MotionState.GROUNDED, MotionState.GROUNDED, new ActionTrajectory(copy), params, ticks);
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(world, profile).verify(action);
        return vr.valid() ? action : null;
    }
}
