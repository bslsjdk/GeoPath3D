package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-23: airborne recovery. While airborne the player's position is NEVER used as a grounded
 * search start. The only allowed continuation is the already validated landing trajectory of the
 * in-flight action, and only when its complete remaining spatial range, landing support and the
 * required world state are still valid in the new snapshot. Otherwise the recovery fails
 * explicitly; no fake landing point is invented.
 */
public final class AirborneRecovery {
    public record Result(boolean safe, List<ActionTrajectory.Sample> continuation,
                         String detail, ReplanFailureReason reason) {
        public static Result reject(ReplanFailureReason reason, String detail) {
            return new Result(false, List.of(), detail, reason);
        }
        public static Result ok(List<ActionTrajectory.Sample> continuation, String detail) {
            return new Result(true, continuation, detail, null);
        }
    }

    private AirborneRecovery() {}

    /**
     * Verifies the remaining trajectory of the in-flight action from sample {@code fromTick}
     * against the new snapshot. The landing must still be a real supported rest, the body's
     * swept volume along the remaining arc must be free of new collisions, and the landing
     * surface must be known. Any uncertainty rejects the recovery.
     */
    public static Result check(EnvironmentSnapshot snapshot, MovementProfile profile,
                               Action action, int fromTick, JumpDynamics.State realState,
                               ChunkCoverage coverage, SupportModel support) {
        if (snapshot == null || profile == null || action == null || realState == null)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "snapshot/profile/action/state required");
        if (fromTick < 0 || fromTick >= action.trajectory().samples().size())
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "fromTick outside trajectory");
        if (realState.onGround())
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "player is already grounded");
        if (profile.requiresGroundSupport() && !snapshot.hasSurfaceProperties())
            return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "snapshot has no surface property map");
        CollisionWorld world = new CollisionWorld(snapshot);
        if (support == null) support = new SupportModel(world, world.defaultPolicy());
        // Always replay the recorded controls with the SNAPSHOT's own surface properties, never
        // the profile's stale/static query: the recovery must reflect the new world materials.
        var envQuery = new io.geopath3d.action.SnapshotMotionQuery(snapshot);
        io.geopath3d.geometry.Shape3D bodyShape = profile.collisionShape();
        if (!(bodyShape instanceof io.geopath3d.geometry.BoxShape))
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "body shape must be a box");
        AABB localBox = bodyShape.worldBounds(io.geopath3d.math.Transform3D.IDENTITY);
        List<ActionTrajectory.Sample> continuation = new ArrayList<>();
        // the action's yaw was locked for the whole trajectory; the remaining controls must be
        // replayed with that same yaw (the real yaw is set by the adapter, this is the source)
        float actionYaw = realState.yawDegrees();
        String yawParam = action.params() == null ? null : action.params().get("yaw");
        if (yawParam != null) {
            try { actionYaw = Float.parseFloat(yawParam); } catch (NumberFormatException ignored) { }
        }
        JumpDynamics.State state = new JumpDynamics.State(realState.position(), realState.velocity(),
                realState.onGround(), actionYaw, realState.sprinting());
        var samples = action.trajectory().samples();
        boolean landed = false;
        int landingTick = -1;
        for (int i = fromTick + 1; i < samples.size(); i++) {
            ActionTrajectory.Sample want = samples.get(i);
            var control = want.control();
            // the trajectory records the control that produced sample i; replay it from the
            // previous sample's state (the real state at fromTick must match the recorded one)
            var prev = samples.get(i - 1);
            if (i == fromTick + 1) {
                double err = realState.position().distance(prev.position());
                if (err > 0.35)
                    return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                            "real state diverged from the action trajectory by " + err);
            }
            JumpDynamics.StepResult step = JumpDynamics.step(profile.motion(), world, bodyShape, state,
                    new JumpDynamics.TickInput(control.forward(), control.sideways(), control.jumping()),
                    samples.size() - fromTick + 5, envQuery);
            if (!step.ok()) {
                String r = step.reason() == null ? "" : step.reason();
                return Result.reject(r.contains("environment") || r.contains("surface")
                                ? ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES
                                : ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "remaining trajectory unsupported at tick " + i + ": " + r);
            }
            AABB before = localBox.translate(state.position());
            AABB after = localBox.translate(step.state().position());
            if (coverage != null && !coverage.coversSwept(before, after))
                return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "remaining landing arc is not fully covered at tick " + i);
            state = step.state();
            continuation.add(new ActionTrajectory.Sample(i, state.position(), state.velocity(),
                    state.onGround(), control));
            if (!landed && state.onGround()) {
                landed = true;
                landingTick = i;
                // the planned landing point must still be where the trajectory lands: a landing
                // at a different height/spot means the original landing support changed
                double landingErr = state.position().distance(want.position());
                if (landingErr > 0.35)
                    return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                            "landing point moved by " + landingErr + " (planned " + want.position()
                                    + ", actual " + state.position() + ")");
                if (profile.requiresGroundSupport() && !support.isSupported(profile, state.position()))
                    return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                            "landing has no ground support at " + state.position());
            }
        }
        if (!landed)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "trajectory ends while still airborne");
        // the remaining trajectory (including the braking tail) must finish at a real supported rest
        if (state.position().distance(action.end()) > 0.5)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "trajectory end moved to " + state.position() + " (planned " + action.end() + ")");
        if (profile.requiresGroundSupport() && !support.isSupported(profile, state.position()))
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "trajectory end has no ground support at " + state.position());
        if (Math.abs(state.velocity().x()) > 0.003 || Math.abs(state.velocity().z()) > 0.003)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "trajectory end is not at rest: v=" + state.velocity());
        return Result.ok(List.copyOf(continuation), "landing trajectory still safe, landing tick " + landingTick);
    }
}
