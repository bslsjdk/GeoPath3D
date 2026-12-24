package io.geopath3d.runtime;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.List;

/**
 * PHASE-24: independent re-verification of a candidate airborne landing trajectory on an
 * immutable snapshot, separate from both ActionGenerator and AirborneRecovery's generator loop.
 * Replays the recorded per-sample controls, checks swept body coverage (non-null), support and
 * unknown materials, and returns the landing tick, landing position and rest velocity.
 */
public final class AirborneRecoveryVerifier {
    public record Verdict(boolean safe, int landingTick, AABB landingBox, Vector3v restVelocity,
                          String reason, ReplanFailureReason failureReason) {}
    // simple immutable record wrapper for velocity so older callers don't depend on extra deps
    public record Vector3v(double x, double y, double z) {}

    private AirborneRecoveryVerifier() {}

    public static Verdict verify(EnvironmentSnapshot snapshot, MovementProfile profile,
                                 JumpDynamics.State initial, List<ActionTrajectory.Sample> trajectory,
                                 ChunkCoverage coverage, SupportModel support) {
        if (snapshot == null || profile == null || initial == null || trajectory == null || trajectory.size() < 2)
            return new Verdict(false, -1, null, null, "missing snapshot/profile/state/trajectory",
                    ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        if (coverage == null)
            return new Verdict(false, -1, null, null, "chunk coverage is null",
                    ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        CollisionWorld world = new CollisionWorld(snapshot);
        if (support == null) support = new SupportModel(world, world.defaultPolicy());
        var env = new SnapshotMotionQuery(snapshot);
        var body = profile.collisionShape();
        AABB localBox = body.worldBounds(Transform3D.IDENTITY);
        JumpDynamics.State st = initial;
        int landingTick = -1;
        for (int i = 1; i < trajectory.size(); i++) {
            var ctl = trajectory.get(i).control();
            var step = JumpDynamics.step(profile.motion(), world, body, st,
                    new JumpDynamics.TickInput(ctl.forward(), ctl.sideways(), ctl.jumping()),
                    trajectory.size() + 10, env);
            if (!step.ok())
                return new Verdict(false, -1, null, null, "step unsupported: " + step.reason(),
                        ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES);
            AABB before = localBox.translate(st.position());
            AABB after = localBox.translate(step.state().position());
            if (!coverage.coversSwept(before, after) || !coverage.covers(groundProbe(after)))
                return new Verdict(false, -1, null, null, "uncovered swept body/ground at tick " + i,
                        ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
            st = step.state();
            if (st.onGround() && landingTick < 0) {
                landingTick = i;
                if (!support.isSupported(profile, st.position()))
                    return new Verdict(false, landingTick, localBox.translate(st.position()), null,
                            "landing has no ground support", ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
            }
        }
        if (landingTick < 0)
            return new Verdict(false, -1, null, null, "never lands",
                    ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        var last = trajectory.get(trajectory.size() - 1).position();
        if (st.position().distance(last) > 1e-6)
            return new Verdict(false, landingTick, null, null, "trajectory samples do not match replayed physics",
                    ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        if (Math.abs(st.velocity().x()) >= 0.003 || Math.abs(st.velocity().z()) >= 0.003)
            return new Verdict(false, landingTick, localBox.translate(st.position()),
                    new Vector3v(st.velocity().x(), st.velocity().y(), st.velocity().z()),
                    "does not end at horizontal rest", ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        if (!support.isSupported(profile, st.position()))
            return new Verdict(false, landingTick, null, null, "final rest has no support",
                    ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE);
        return new Verdict(true, landingTick, localBox.translate(st.position()),
                new Vector3v(st.velocity().x(), st.velocity().y(), st.velocity().z()), "verified", null);
    }

    private static AABB groundProbe(AABB body) {
        return AABB.of(body.minX(), body.minY() - 1.5, body.minZ(), body.maxX(), body.minY(), body.maxZ());
    }
}
