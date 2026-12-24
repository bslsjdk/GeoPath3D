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
}
