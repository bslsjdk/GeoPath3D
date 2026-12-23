package io.geopath3d.action;

import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-22: pure-core real-client per-tick motion calibration. A real-client harness records
 * each tick's initial state and inputs; this class replays those inputs through JumpDynamics
 * (with an explicit environment query) and compares every tick with the real observed state.
 * The comparison logic is Minecraft-free and unit-tested with synthetic series; the real
 * client provides the recorded series.
 */
public final class ClientCalibration {
    /** One recorded real tick. Tick 0 is the initial state; tick i >= 1 carries the input. */
    public record TickRecord(int tick, Vector3 position, Vector3 velocity, boolean onGround,
                             float yaw, double forward, double sideways, boolean jumping,
                             boolean horizontalCollision, boolean verticalCollision, boolean groundCollision,
                             double slipperiness, double stepHeight, double jumpVelocity, double gravity,
                             String phase) {}

    public record TickError(int tick, double positionError, double velocityError,
                            boolean onGroundMatch, boolean collisionMatch) {}

    public record Result(boolean supported, String reason, List<TickError> errors,
                         double maxPositionError, double meanPositionError, double maxVelocityError,
                         int landingTickReal, int landingTickModel, double landingPointError,
                         int collisionMismatches, int onGroundMismatches) {}

    private ClientCalibration() {}

    /**
     * Replays the recorded inputs from tick 0's state and compares to the real ticks.
     * The initial state's yaw/onGround come from tick 0; the input of tick i is applied in
     * transition i-1 -> i. Returns UNSUPPORTED when the model cannot represent the recorded
     * physics (e.g. unknown material or unsupported collision shape).
     */
    public static Result compare(List<TickRecord> real, MotionParameters p,
                                 io.geopath3d.environment.CollisionWorld world,
                                 io.geopath3d.geometry.Shape3D bodyShape,
                                 EnvironmentMotionQuery environment) {
        if (real == null || real.size() < 2) return new Result(false, "not enough recorded ticks", List.of(), 0, 0, 0, -1, -1, 0, 0, 0);
        TickRecord first = real.get(0);
        JumpDynamics.State state = new JumpDynamics.State(first.position(), first.velocity(), first.onGround(),
                first.yaw(), false);
        List<TickError> errors = new ArrayList<>();
        double maxP = 0, sumP = 0, maxV = 0;
        int collisionMismatch = 0, onGroundMismatch = 0;
        int landingReal = -1, landingModel = -1;
        double landingError = 0;
        boolean leftReal = !first.onGround(), leftModel = !first.onGround();
        Vector3 landingRealPos = null, landingModelPos = null;
        for (int i = 1; i < real.size(); i++) {
            TickRecord rec = real.get(i);
            JumpDynamics.StepResult sr = JumpDynamics.step(p, world, bodyShape, state,
                    new JumpDynamics.TickInput(rec.forward(), rec.sideways(), rec.jumping()),
                    real.size(), environment);
            if (!sr.ok()) return new Result(false, "model step unsupported at tick " + i + ": " + sr.reason(),
                    errors, maxP, errors.isEmpty() ? 0 : sumP / errors.size(), maxV, landingReal, landingModel,
                    landingError, collisionMismatch, onGroundMismatch);
            state = sr.state();
            if (!state.onGround()) leftModel = true;
            if (!rec.onGround()) leftReal = true;
            if (leftModel && landingModel < 0 && state.onGround()) { landingModel = i; landingModelPos = state.position(); }
            if (leftReal && landingReal < 0 && rec.onGround()) { landingReal = i; landingRealPos = rec.position(); }
            double ep = state.position().distance(rec.position());
            double ev = state.velocity().distance(rec.velocity());
            maxP = Math.max(maxP, ep); sumP += ep; maxV = Math.max(maxV, ev);
            boolean og = state.onGround() == rec.onGround();
            if (!og) onGroundMismatch++;
            boolean modelHitH = sr.hitX() || sr.hitZ();
            boolean realHitH = rec.horizontalCollision();
            boolean modelGround = sr.groundCollision();
            boolean realGround = rec.groundCollision();
            boolean collMatch = modelHitH == realHitH && modelGround == realGround;
            if (!collMatch) collisionMismatch++;
            errors.add(new TickError(i, ep, ev, og, collMatch));
        }
        if (landingReal >= 0 && landingModel >= 0 && landingRealPos != null && landingModelPos != null)
            landingError = landingRealPos.distance(landingModelPos);
        return new Result(true, null, errors, maxP, sumP / errors.size(), maxV,
                landingReal, landingModel, landingError, collisionMismatch, onGroundMismatch);
    }
}
