package io.geopath3d.runtime;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-23: safe braking trajectory for a moving grounded player.
 *
 * The real player's state is NEVER turned into a fake rest start. A braking trajectory is
 * simulated with zero movement input from the CURRENT position/velocity using the current
 * terrain parameters; it is only accepted when every tick is supported by known physics, the
 * complete swept body volume is covered, the player comes to a real rest (grounded, horizontal
 * velocity below the vanilla zero threshold) on a supported surface, and no unknown material is
 * involved. Otherwise the caller must fail with the concrete reason and release input.
 */
public final class BrakePlanner {
    public record BrakePlan(List<ActionTrajectory.Sample> samples,
                            JumpDynamics.State finalState, int ticks) {}

    public record Result(BrakePlan plan, ReplanFailureReason reason, String detail) {
        public boolean ok() { return plan != null; }
        public static Result reject(ReplanFailureReason reason, String detail) {
            return new Result(null, reason, detail);
        }
    }

    private BrakePlanner() {}

    /**
     * Simulates a zero-input braking trajectory from the real current state. The profile must
     * carry motion parameters; when its environment query is missing the snapshot's own surface
     * map is used (unknown material still rejects).
     */
    public static Result plan(EnvironmentSnapshot snapshot, MotionParameters motion,
                              MovementProfile profile, Vector3 position, Vector3 velocity,
                              boolean onGround, float yaw, ChunkCoverage coverage, int maxTicks) {
        if (coverage == null)
            return Result.reject(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                    "brake coverage must be non-null so unknown space is never treated as safe ground");
        if (snapshot == null || motion == null || profile == null || position == null || velocity == null)
            return Result.reject(ReplanFailureReason.PLAYER_STATE_UNSTABLE, "snapshot/motion/profile/state required");
        if (!onGround) return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                "player is airborne; braking is only defined on the ground");
        if (profile.requiresGroundSupport() && !snapshot.hasSurfaceProperties())
            return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "snapshot has no surface property map; material is unknown");
        Shape3D bodyShape = profile.collisionShape();
        if (!(bodyShape instanceof io.geopath3d.geometry.BoxShape))
            return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES, "body shape must be a box");
        CollisionWorld world = new CollisionWorld(snapshot);
        var envQuery = profile.environmentQuery() != null
                ? profile.environmentQuery() : new SnapshotMotionQuery(snapshot);
        SupportModel support = new SupportModel(world, world.defaultPolicy());
        JumpDynamics.State state = new JumpDynamics.State(position, velocity, true, yaw, false);
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, position, velocity, true, ActionTrajectory.Control.NONE));
        AABB localBox = bodyShape.worldBounds(Transform3D.IDENTITY);
        int limit = Math.max(1, maxTicks);
        for (int t = 1; t <= limit; t++) {
            JumpDynamics.StepResult step = JumpDynamics.step(motion, world, bodyShape, state,
                    JumpDynamics.TickInput.NONE, limit, envQuery);
            if (!step.ok()) {
                String r = step.reason() == null ? "" : step.reason();
                return Result.reject(r.contains("environment") || r.contains("surface")
                                ? ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES
                                : ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, "brake step unsupported: " + r);
            }
            // complete swept volume coverage: previous body box plus movement delta must be covered
            AABB before = localBox.translate(state.position());
            AABB after = localBox.translate(step.state().position());
            AABB probeBefore = AABB.of(before.minX(), before.minY() - 1.5, before.minZ(), before.maxX(), before.minY(), before.maxZ());
            AABB probeAfter = AABB.of(after.minX(), after.minY() - 1.5, after.minZ(), after.maxX(), after.minY(), after.maxZ());
            if (!coverage.coversSwept(before, after) || !coverage.covers(probeBefore) || !coverage.covers(probeAfter))
                return Result.reject(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                        "brake swept volume is not fully covered at tick " + t);
            state = step.state();
            samples.add(new ActionTrajectory.Sample(t, state.position(), state.velocity(), state.onGround(),
                    ActionTrajectory.Control.NONE));
            boolean rest = state.onGround()
                    && Math.abs(state.velocity().x()) < motion.velocityZeroThreshold()
                    && Math.abs(state.velocity().z()) < motion.velocityZeroThreshold();
            if (rest) {
                // one more zero-input tick: vanilla's 0.003 clamp zeroes the residual horizontal
                // velocity at the start of the tick (position unchanged), giving the exact rest
                // state the action contract uses as its macro boundary
                JumpDynamics.StepResult settle = JumpDynamics.step(motion, world, bodyShape, state,
                        JumpDynamics.TickInput.NONE, limit, envQuery);
                if (!settle.ok())
                    return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                            "brake rest settle unsupported: " + settle.reason());
                state = settle.state();
                samples.add(new ActionTrajectory.Sample(t + 1, state.position(), state.velocity(),
                        state.onGround(), ActionTrajectory.Control.NONE));
                if (profile.requiresGroundSupport() && !support.isSupported(profile, state.position()))
                    return Result.reject(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                            "brake came to rest without ground support at " + state.position());
                return new Result(new BrakePlan(List.copyOf(samples), state, t + 1), null, "");
            }
            if (step.groundCollision() && t >= 2
                    && Math.abs(state.velocity().x()) < motion.velocityZeroThreshold()
                    && Math.abs(state.velocity().z()) < motion.velocityZeroThreshold())
                return Result.reject(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, "stopped without support");
        }
        return Result.reject(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE,
                "braking did not reach rest within " + limit + " ticks");
    }
}
