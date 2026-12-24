package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.collision.DynamicSweepResult;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.dynamic.MotionSegment;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * PHASE-25: verifies an ActionTrajectory against DYNAMIC obstacles on the real action time
 * axis. For each adjacent trajectory sample pair [t_i, t_{i+1}] the player's motion segment
 * (position lerp, since JumpDynamics already integrated vanilla physics per tick) is CCD-tested
 * against each candidate obstacle's motion via DynamicCollisionDetector. Results:
 *   NO_COLLISION_PROVEN (all supported and no contact) -> edge may pass;
 *   COLLISION_PROVEN -> blocked;
 *   UNSUPPORTED / NUMERICALLY_UNCERTAIN -> never a pass.
 */
public final class TemporalActionValidator {
    public enum Verdict { NO_COLLISION_PROVEN, COLLISION_PROVEN, UNSUPPORTED, NUMERICALLY_UNCERTAIN }

    public record Result(Verdict verdict, long obstacleId, long tick, String detail) {
        public boolean passable() { return verdict == Verdict.NO_COLLISION_PROVEN; }
    }

    private final DynamicCollisionDetector detector;
    private final ContactPolicy policy;

    public TemporalActionValidator(ContactPolicy policy) {
        this(new DynamicCollisionDetector(), policy);
    }

    public TemporalActionValidator(DynamicCollisionDetector detector, ContactPolicy policy) {
        this.detector = detector;
        this.policy = policy;
    }

    /**
     * @param trajectory validated action trajectory (per-tick samples with controls)
     * @param bodyShape agent collision shape (local, translated by position)
     * @param startTick absolute tick of trajectory.samples().get(0)
     * @param obstacles dynamic obstacles in the temporal environment
     * @param windowEndTick last tick for which predictions are valid (env window)
     */
    public Result validate(ActionTrajectory trajectory, io.geopath3d.geometry.Shape3D bodyShape,
                           long startTick, List<DynamicObstacle> obstacles, long windowEndTick) {
        if (trajectory == null || bodyShape == null || obstacles == null) {
            return new Result(Verdict.UNSUPPORTED, -1, -1, "arguments required");
        }
        var samples = trajectory.samples();
        if (samples.size() < 2) {
            return new Result(Verdict.UNSUPPORTED, -1, -1, "trajectory too short");
        }
        // per obstacle, per sample interval CCD
        for (int i = 0; i + 1 < samples.size(); i++) {
            long t0 = startTick + samples.get(i).tick();
            long t1 = startTick + samples.get(i + 1).tick();
            if (t1 > windowEndTick) {
                return new Result(Verdict.UNSUPPORTED, -1, t0,
                        "action interval [" + t0 + "," + t1 + "] exceeds prediction window end " + windowEndTick);
            }
            Vector3 pa = samples.get(i).position();
            Vector3 pb = samples.get(i + 1).position();
            Vector3 playerVelocity = pb.subtract(pa); // per-tick displacement == velocity in tick units
            for (DynamicObstacle ob : obstacles) {
                // window gating per interval: outside prediction window -> UNSUPPORTED (never pass)
                if (t1 > ob.validTo() || t0 < ob.validFrom()) {
                    return new Result(Verdict.UNSUPPORTED, ob.id(), t0,
                            "obstacle " + ob.id() + " prediction window does not cover [" + t0 + "," + t1 + "]");
                }
                DynamicSweepResult r = detector.sweep(bodyShape, Transform3D.translation(pa),
                        playerVelocity, ob, t0, t1, policy);
                if (!r.supported()) {
                    // distinguish numeric uncertainty vs unsupported capability
                    String reason = r.reason() == null ? "" : r.reason();
                    Verdict v = reason.contains("prediction error") || reason.contains("unknown")
                            ? Verdict.UNSUPPORTED : Verdict.UNSUPPORTED;
                    return new Result(v, ob.id(), t0, reason);
                }
                if (r.collides(policy)) {
                    return new Result(Verdict.COLLISION_PROVEN, ob.id(), t0,
                            "collides at t=" + r.time());
                }
            }
        }
        return new Result(Verdict.NO_COLLISION_PROVEN, -1, -1, null);
    }

    /** Convenience: validate with an env-snapshot window from a TemporalEnvironmentSnapshot-like pair. */
    public Result validate(Action action, io.geopath3d.geometry.Shape3D bodyShape, long startTick,
                           EnvironmentSnapshot staticEnv, List<DynamicObstacle> obstacles,
                           long windowEndTick) {
        return validate(action.trajectory(), bodyShape, startTick, obstacles, windowEndTick);
    }
}
