package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.EnvironmentMotionQuery;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-24: airborne recovery.
 *
 * While airborne the player's position is NEVER used as a grounded search start. Every landing
 * trajectory is simulated with {@link JumpDynamics} against the immutable snapshot using
 * {@link SnapshotMotionQuery}, and its ENTIRE swept body volume is checked against a non-null
 * {@link ChunkCoverage}: null coverage, uncovered bounds, UNLOADED/UPDATING columns and unknown
 * surface properties all reject. No local-snapshot-outside region is treated as air.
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
     * Verifies the remaining trajectory of an in-flight action from sample {@code fromTick}
     * against the new snapshot. Coverage must be non-null and cover every remaining swept body
     * volume plus the landing support probe area.
     */
    public static Result check(EnvironmentSnapshot snapshot, MovementProfile profile,
                               Action action, int fromTick, JumpDynamics.State realState,
                               ChunkCoverage coverage, SupportModel support) {
        if (snapshot == null || profile == null || action == null || realState == null)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "snapshot/profile/action/state required");
        if (coverage == null)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "chunk coverage is required: unknown/unloaded space is never treated as empty air");
        if (fromTick < 0 || fromTick >= action.trajectory().samples().size())
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "fromTick outside trajectory");
        if (realState.onGround())
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "player is already grounded");
        if (profile.requiresGroundSupport() && !snapshot.hasSurfaceProperties())
            return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                    "snapshot has no surface property map");
        CollisionWorld world = new CollisionWorld(snapshot);
        if (support == null) support = new SupportModel(world, world.defaultPolicy());
        var envQuery = new SnapshotMotionQuery(snapshot);
        io.geopath3d.geometry.Shape3D bodyShape = profile.collisionShape();
        if (!(bodyShape instanceof io.geopath3d.geometry.BoxShape))
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "body shape must be a box");
        AABB localBox = bodyShape.worldBounds(Transform3D.IDENTITY);

        float actionYaw = realState.yawDegrees();
        String yawParam = action.params() == null ? null : action.params().get("yaw");
        if (yawParam != null) {
            try { actionYaw = Float.parseFloat(yawParam); } catch (NumberFormatException ignored) { }
        }
        JumpDynamics.State state = new JumpDynamics.State(realState.position(), realState.velocity(),
                realState.onGround(), actionYaw, realState.sprinting());
        List<ActionTrajectory.Sample> continuation = new ArrayList<>();
        var samples = action.trajectory().samples();
        boolean landed = false;
        int landingTick = -1;
        for (int i = fromTick + 1; i < samples.size(); i++) {
            ActionTrajectory.Sample want = samples.get(i);
            var control = want.control();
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
            if (!coverage.coversSwept(before, after))
                return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "remaining landing arc is not fully covered at tick " + i);
            // also cover the ground block under the after position for surface/support reads
            if (!coverage.covers(groundProbeBox(after)))
                return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "ground surface below the trajectory is not fully covered at tick " + i);
            state = step.state();
            continuation.add(new ActionTrajectory.Sample(i, state.position(), state.velocity(),
                    state.onGround(), control));
            if (!landed && state.onGround()) {
                landed = true;
                landingTick = i;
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
        AABB endBody = localBox.translate(state.position());
        if (!coverage.covers(endBody) || !coverage.covers(groundProbeBox(endBody)))
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                    "landing endpoint/support is outside chunk coverage");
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

    /**
     * PHASE-24: computes a NEW verified safe landing trajectory from the real airborne state.
     * Tries zero-input descent first, then a bounded set of lateral steering options (keeping the
     * real yaw and real horizontal velocity, never resetting velocity to zero mid-air), plus the
     * braking tail after landing until real rest on supported ground. Coverage is mandatory.
     */
    public static Result solve(EnvironmentSnapshot snapshot, MovementProfile profile,
                               JumpDynamics.State realState, Vector3 preferredLanding,
                               ChunkCoverage coverage, SupportModel support, int maxTicks) {
        if (snapshot == null || profile == null || realState == null)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "snapshot/profile/state required");
        if (coverage == null)
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "chunk coverage required for landing solve");
        if (realState.onGround())
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "player already grounded");
        if (!snapshot.hasSurfaceProperties())
            return Result.reject(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES, "no surface property map");
        if (support == null) {
            CollisionWorld w = new CollisionWorld(snapshot);
            support = new SupportModel(w, w.defaultPolicy());
        }
        // (forward, sideways) candidates: zero input first, then small steering angles away from
        // obstacles toward open space. Each candidate is verified end-to-end to a real rest.
        double[][] candidates = {
                {0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}, {1.0, 1.0}, {1.0, -1.0},
                {0.6, 0.0}, {0.0, 0.6}, {0.0, -0.6}, {0.8, 0.3}, {0.8, -0.3}
        };
        int limit = Math.max(8, maxTicks);
        ReplanFailureReason lastReason = ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE;
        String lastDetail = "no candidate landing";
        for (double[] c : candidates) {
            // a steering option must respect unobstructed air: it may not fly THROUGH new solid
            // blocks (JumpDynamics slides along walls, which is legal for braking tails, not for
            // re-routing an airborne body into a wall). simulateLanding checks body penetration.
            Result r = simulateLanding(snapshot, profile, realState, c[0], c[1], coverage, support, limit);
            if (r.safe()) return r;
            lastReason = r.reason() == null ? lastReason : r.reason();
            lastDetail = r.detail();
            if (lastReason == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES) {
                // unknown material at this position cannot be solved by steering input
                return r;
            }
        }
        return Result.reject(lastReason, lastDetail);
    }

    /** Simulates one steering profile from the real airborne state to a real supported rest. */
    private static Result simulateLanding(EnvironmentSnapshot snapshot, MovementProfile profile,
                                          JumpDynamics.State realState, double fwd, double side,
                                          ChunkCoverage coverage, SupportModel support, int maxTicks) {
        CollisionWorld world = new CollisionWorld(snapshot);
        var envQuery = new SnapshotMotionQuery(snapshot);
        io.geopath3d.geometry.Shape3D bodyShape = profile.collisionShape();
        if (!(bodyShape instanceof io.geopath3d.geometry.BoxShape))
            return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, "body shape must be a box");
        AABB localBox = bodyShape.worldBounds(Transform3D.IDENTITY);
        JumpDynamics.State state = realState;
        List<ActionTrajectory.Sample> samples = new ArrayList<>();
        samples.add(new ActionTrajectory.Sample(0, state.position(), state.velocity(), state.onGround(),
                ActionTrajectory.Control.NONE));
        boolean landed = false;
        int landedAt = -1;
        // phase 1: airborne steering (forward input while descending; zero once on ground)
        for (int t = 1; t <= maxTicks; t++) {
            double inF = landed ? 0.0 : fwd;
            double inS = landed ? 0.0 : side;
            // after landing apply mild opposite braking via zero-input (vanilla ground friction)
            if (landed) { inF = 0; inS = 0; }
            JumpDynamics.StepResult step = JumpDynamics.step(profile.motion(), world, bodyShape, state,
                    new JumpDynamics.TickInput(inF, inS, false), maxTicks + 10, envQuery);
            if (!step.ok()) {
                String r = step.reason() == null ? "" : step.reason();
                return Result.reject(r.contains("environment") || r.contains("surface")
                                ? ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES
                                : ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "landing sim unsupported at tick " + t + ": " + r);
            }
            AABB before = localBox.translate(state.position());
            AABB after = localBox.translate(step.state().position());
            if (world.testCollision(bodyShape, Transform3D.translation(step.state().position()),
                    io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING).isColliding(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING)) {
                // If this step penetrated a solid body (not the ground landing itself), reject.
                // Ground landing is detected as groundCollision with near-zero y penetration.
                if (!step.groundCollision())
                    return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                            "steering option collides with solid geometry at tick " + t);
            }
            if (!coverage.coversSwept(before, after) || !coverage.covers(groundProbeBox(after)))
                return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                        "landing arc/support exceeds coverage at tick " + t);
            state = step.state();
            samples.add(new ActionTrajectory.Sample(t, state.position(), state.velocity(), state.onGround(),
                    new ActionTrajectory.Control(inF, inS, false)));
            if (state.onGround() && !landed) {
                landed = true;
                landedAt = t;
            }
            if (landed && t - landedAt >= 2
                    && Math.abs(state.velocity().x()) < profile.motion().velocityZeroThreshold()
                    && Math.abs(state.velocity().z()) < profile.motion().velocityZeroThreshold()) {
                if (profile.requiresGroundSupport() && !support.isSupported(profile, state.position()))
                    return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                            "landing rest position has no ground support at " + state.position());
                return Result.ok(List.copyOf(samples), "solved landing at tick " + landedAt
                        + " steering=(" + fwd + "," + side + ")");
            }
        }
        return Result.reject(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE,
                "no rest landing within " + maxTicks + " ticks");
    }

    private static AABB groundProbeBox(AABB body) {
        return AABB.of(body.minX(), body.minY() - 1.5, body.minZ(),
                body.maxX(), body.minY(), body.maxZ());
    }
}
