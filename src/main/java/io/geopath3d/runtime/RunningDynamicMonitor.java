package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.DynamicCollisionDetector;
import io.geopath3d.collision.DynamicSweepResult;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;

import java.util.List;

/**
 * PHASE-26 P0-4: RUNNING-state dynamic safety monitor.
 *
 * Every tick the remaining part of the current action macro (from the current action tick to
 * the action end) is re-validated against the latest dynamic observations on the ABSOLUTE tick
 * axis. The old control must be blocked BEFORE it is applied again when any of these hold:
 *  - an entity's (error-inflated) swept volume can collide with the remaining trajectory;
 *  - a prediction window expires before the remaining action completes (cannot prove safety);
 *  - an UNKNOWN model is inside the corridor (it can never be treated as static);
 *  - the dynamic revision is stale (observations changed after the plan was accepted);
 *  - the observation outcome is failed / not initialized / expired.
 *
 * The monitor never modifies the path: it returns a risk verdict + reason; the execution layer
 * releases input first and then starts recovery or fails explicitly.
 */
public final class RunningDynamicMonitor {
    public record Verdict(boolean risk, String reason, int checkedIntervals, int obstacles) {
        public static Verdict safe(int intervals, int obstacles) {
            return new Verdict(false, null, intervals, obstacles);
        }
        public static Verdict risk(String reason) { return new Verdict(true, reason, 0, 0); }
    }

    private final DynamicCollisionDetector detector = new DynamicCollisionDetector();
    private final ContactPolicy policy;
    private io.geopath3d.action.Action cachedBoundsAction;
    private io.geopath3d.movement.MovementProfile cachedBoundsProfile;
    private AABB[] cachedSuffixBounds;

    public RunningDynamicMonitor(ContactPolicy policy) {
        if (policy == null) throw new IllegalArgumentException("policy required");
        this.policy = policy;
    }

    /**
     * @param action          the action macro currently executing
     * @param actionTick      ticks of the action already issued (0-based)
     * @param nowTick         absolute tick of the check
     * @param windowEndTick   last tick the planner's prediction horizon covers
     * @param profile         movement profile (collision shape)
     * @param obstacles       adapted dynamic obstacles (absolute tick axis)
     */
    public Verdict check(Action action, int actionTick, long nowTick, long windowEndTick,
                         MovementProfile profile, List<DynamicObstacle> obstacles) {
        return check(action, actionTick, nowTick, windowEndTick, profile, obstacles, null, null);
    }

    /**
     * PHASE-33: validates a FUTURE step starting at absolute tick {@code stepStartTick} over the
     * full prediction horizon window {@code windowEndTick}.
     *
     * Unlike {@link #check(Action, int, long, long, MovementProfile, List)}, this method is for
     * re-validating a shifted schedule BEFORE execution: the step's trajectory intervals are
     * placed on absolute ticks {@code stepStartTick + (sample.tick - firstSample.tick)} and every
     * relevant obstacle's prediction window must cover {@code [stepStartTick, endTick]}.
     * A future step tick is never treated as the observation time "now" — expiry is decided
     * by whether the window covers the step, not by comparing the future tick to validTo.
     */
    public Verdict checkFutureStep(Action action, long stepStartTick, long windowEndTick,
                                   MovementProfile profile, List<DynamicObstacle> obstacles) {
        if (action == null || profile == null || obstacles == null) {
            return Verdict.risk("monitor arguments missing");
        }
        List<ActionTrajectory.Sample> samples = action.trajectory().samples();
        if (samples.size() < 2) return Verdict.risk("action trajectory too short");
        long firstSampleTick = samples.get(0).tick();
        long endTick = stepStartTick + (samples.get(samples.size() - 1).tick() - firstSampleTick);
        if (endTick > windowEndTick) {
            return Verdict.risk("step ends at " + endTick + " beyond prediction horizon " + windowEndTick);
        }
        var body = profile.collisionShape();
        AABB trajBounds = null;
        for (var smp : samples) {
            AABB b = body.worldBounds(Transform3D.translation(smp.position()));
            trajBounds = trajBounds == null ? b : trajBounds.union(b);
        }
        int intervals = 0;
        for (DynamicObstacle ob : obstacles) {
            if (ob.validFrom() > endTick) continue; // obstacle only exists after this step
            AABB relevantBounds;
            try {
                double bStart = Math.max(ob.validFrom(), (double) stepStartTick);
                double bEnd = Math.min(ob.validTo(), (double) endTick);
                if (bEnd <= bStart) {
                    // PHASE-33: an EXPIRED prediction is never "safe": if its last-known
                    // inflated volume intersects the step it stays a risk (Phase-26 contract).
                    // A purely future obstacle (validFrom > endTick) is irrelevant.
                    if (ob.validTo() < stepStartTick) {
                        long hi = (long) Math.floor(ob.validTo());
                        if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                        AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                        double err = ob.errorAt(hi);
                        if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                        if (last == null || !Double.isFinite(err))
                            return Verdict.risk("obstacle " + ob.id() + " prediction expired and bounds unknown");
                        AABB inflated = new AABB(
                                new Vector3(last.minX() - err, last.minY() - err, last.minZ() - err),
                                new Vector3(last.maxX() + err, last.maxY() + err, last.maxZ() + err));
                        if (inflated.intersects(trajBounds))
                            return Verdict.risk("obstacle " + ob.id()
                                    + " prediction expired before step [" + stepStartTick + "," + endTick + "]");
                    }
                    continue;
                }
                relevantBounds = ob.boundsOver(bStart, bEnd);
            } catch (RuntimeException ex) {
                return Verdict.risk("obstacle " + ob.id() + " bounds unavailable: " + ex.getMessage());
            }
            if (relevantBounds == null || !relevantBounds.intersects(trajBounds)) continue;
            if (ob.validFrom() > stepStartTick || ob.validTo() < endTick) {
                return Verdict.risk("obstacle " + ob.id() + " prediction window ["
                        + (long) ob.validFrom() + "," + (long) ob.validTo() + "] does not cover step ["
                        + stepStartTick + "," + endTick + "]");
            }
            var seg = ob.motionOver(stepStartTick, endTick);
            if (seg == null || !seg.supported() || !seg.isConstantVelocity()) {
                return Verdict.risk("obstacle " + ob.id() + " motion model not provable (UNKNOWN)");
            }
            double err = ob.maxErrorOver(stepStartTick, endTick);
            if (!Double.isFinite(err)) return Verdict.risk("obstacle " + ob.id() + " error bound unknown");
            for (int i = 0; i + 1 < samples.size(); i++) {
                long t0 = stepStartTick + (samples.get(i).tick() - firstSampleTick);
                long t1 = stepStartTick + (samples.get(i + 1).tick() - firstSampleTick);
                if (t1 <= t0) continue;
                Vector3 pa = samples.get(i).position(), pb = samples.get(i + 1).position();
                Vector3 v = pb.subtract(pa);
                DynamicSweepResult r = detector.sweep(body, Transform3D.translation(pa), v, ob, t0, t1, policy);
                intervals++;
                if (!r.supported()) return Verdict.risk("ccd unsupported for obstacle " + ob.id() + ": " + r.reason());
                if (r.collides(policy)) return Verdict.risk("collision with obstacle " + ob.id() + " at t=" + r.time());
            }
        }
        return Verdict.safe(intervals, obstacles.size());
    }

    /** Overload with dual revision gate: observed revision vs current revision. */
    public Verdict check(Action action, int actionTick, long nowTick, long windowEndTick,
                         MovementProfile profile, List<DynamicObstacle> obstacles,
                         Long observedRevision, Long currentRevision) {
        if (action == null || profile == null || obstacles == null) {
            return Verdict.risk("monitor arguments missing");
        }
        if (observedRevision != null && currentRevision != null && observedRevision != currentRevision) {
            return Verdict.risk("dynamic revision stale: observed=" + observedRevision
                    + " current=" + currentRevision);
        }
        List<ActionTrajectory.Sample> samples = action.trajectory().samples();
        int startIndex = Math.max(0, Math.min(actionTick, samples.size() - 1));
        if (startIndex >= samples.size() - 1) {
            // action already complete; nothing remaining to check
            return Verdict.safe(0, obstacles.size());
        }
        // remaining interval spans [startTick, actionEndTick]; each sample i is at nowTick + (i - actionTick)
        long endTick = nowTick + (samples.size() - 1 - startIndex);
        if (endTick > windowEndTick) {
            return Verdict.risk("remaining action ends at " + endTick + " beyond prediction horizon " + windowEndTick);
        }
        var body = profile.collisionShape();
        // PHASE-37: broad phase over the remaining trajectory volume. Action trajectories are
        // immutable, so the suffix bounds are computed once per (action, profile) and reused
        // every tick; the broad phase remains exact (same boxes, same startIndex slice).
        AABB remainingBounds = suffixBounds(action, profile, samples)[startIndex];
        int intervals = 0;
        for (DynamicObstacle ob : obstacles) {
            // window gate: an obstacle relevant to the remaining time range whose window does not
            // cover it cannot be proven safe -> risk
            // spatial relevance FIRST (cheap, and a far-away obstacle must not force a window
            // risk on the remaining action). Use the obstacle's own valid window for the bounds.
            try {
                // broad phase over the remaining action interval intersected with the
                // obstacle's window. The previous expression (min(validTo, max(validTo, now)))
                // inverted the range whenever nowTick < validFrom (future obstacle), throwing
                // and being treated as a risk.
                double bStart = Math.max(ob.validFrom(), nowTick);
                double bEnd = Math.min(ob.validTo(), endTick);
                if (bEnd < bStart) {
                    // PHASE-32: distinguish an EXPIRED prediction from a purely FUTURE obstacle.
                    // An expired window is never "safe": if its last-known inflated volume
                    // intersects the remaining trajectory it stays a risk (Phase-26 contract).
                    // A future obstacle (validFrom > endTick) is irrelevant to this action.
                    if (ob.validTo() < nowTick) {
                        long hi = (long) Math.floor(ob.validTo());
                        if (hi < (long) Math.ceil(ob.validFrom())) hi = (long) Math.ceil(ob.validFrom());
                        AABB last = ob.shape().worldBounds(ob.transformAt(hi));
                        double err = ob.errorAt(hi);
                        if (!Double.isFinite(err)) err = ob.maxErrorOver((long) Math.ceil(ob.validFrom()), hi);
                        if (last == null || !Double.isFinite(err))
                            return Verdict.risk("obstacle " + ob.id() + " prediction expired and bounds unknown");
                        AABB inflated = new AABB(
                                new Vector3(last.minX() - err, last.minY() - err, last.minZ() - err),
                                new Vector3(last.maxX() + err, last.maxY() + err, last.maxZ() + err));
                        if (inflated.intersects(remainingBounds))
                            return Verdict.risk("obstacle " + ob.id()
                                    + " prediction expired before remaining action");
                    }
                    continue;
                }
                AABB obBounds = ob.boundsOver(bStart, bEnd);
                if (obBounds == null) continue;
                if (!obBounds.intersects(remainingBounds)) continue;
            } catch (RuntimeException ex) {
                return Verdict.risk("obstacle " + ob.id() + " bounds unavailable: " + ex.getMessage());
            }
            // window gate: a spatially relevant obstacle whose prediction window does not cover
            // the remaining action cannot be proven safe -> risk
            if (ob.validFrom() > nowTick || ob.validTo() < endTick) {
                return Verdict.risk("obstacle " + ob.id() + " prediction window ["
                        + ob.validFrom() + "," + ob.validTo() + "] does not cover remaining action ["
                        + nowTick + "," + endTick + "]");
            }
            // UNKNOWN model inside the corridor is always risk (never static)
            var seg = ob.motionOver(nowTick, endTick);
            if (seg == null || !seg.supported() || !seg.isConstantVelocity()) {
                return Verdict.risk("obstacle " + ob.id() + " motion model not provable (UNKNOWN)");
            }
            double err = ob.maxErrorOver(nowTick, endTick);
            if (!Double.isFinite(err)) {
                return Verdict.risk("obstacle " + ob.id() + " error bound unknown");
            }
            // per-interval CCD over the remaining trajectory
            for (int i = startIndex; i + 1 < samples.size(); i++) {
                long t0 = nowTick + (i - startIndex);
                long t1 = t0 + 1;
                Vector3 pa = samples.get(i).position();
                Vector3 pb = samples.get(i + 1).position();
                Vector3 v = pb.subtract(pa);
                DynamicSweepResult r = detector.sweep(body, Transform3D.translation(pa), v, ob, t0, t1, policy);
                intervals++;
                if (!r.supported()) {
                    return Verdict.risk("ccd unsupported for obstacle " + ob.id() + ": " + r.reason());
                }
                if (r.collides(policy)) {
                    return Verdict.risk("collision with obstacle " + ob.id() + " at t=" + r.time());
                }
            }
        }
        return Verdict.safe(intervals, obstacles.size());
    }

    private AABB[] suffixBounds(io.geopath3d.action.Action action,
                                io.geopath3d.movement.MovementProfile profile,
                                List<ActionTrajectory.Sample> samples) {
        if (action == cachedBoundsAction && profile == cachedBoundsProfile && cachedSuffixBounds != null)
            return cachedSuffixBounds;
        var body = profile.collisionShape();
        AABB[] out = new AABB[samples.size()];
        AABB acc = null;
        for (int i = samples.size() - 1; i >= 0; i--) {
            AABB b = body.worldBounds(Transform3D.translation(samples.get(i).position()));
            acc = acc == null ? b : acc.union(b);
            out[i] = acc;
        }
        cachedBoundsAction = action;
        cachedBoundsProfile = profile;
        cachedSuffixBounds = out;
        return out;
    }

    /**
     * Observation outcome gate: a failed / not-initialized / expired observation blocks
     * execution; a successful empty observation is fine (no entities is not "unknown").
     */
    public static boolean observationBlocked(ObservationResult result) {
        if (result == null) return true;
        return switch (result.status()) {
            case SUCCESS_WITH_ENTITIES, SUCCESS_NO_ENTITIES -> false;
            case NOT_INITIALIZED, FAILED, EXPIRED -> true;
        };
    }
}
