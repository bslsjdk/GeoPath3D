package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.ActionTrajectoryVerifier;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.motion.MotionState;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-21: per-tick dynamics and trajectory verification. Expected values are the discrete
 * vanilla 1.21.1 numbers (walk steady speed 0.2159, jump apex ~1.2522, jump land on tick 12).
 */
class Phase21ActionTest {
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final double EPS = 1e-9;

    private static CollisionWorld flat() {
        return new Phase21Fixture.Env().floor().world();
    }

    private static BoxShape player() {
        return new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
    }

    @Test void standingStillDoesNotMove() {
        CollisionWorld w = flat();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        // first tick from vy=0 falls 0.0784 and lands (vanilla: dy=0 gives no vertical collision)
        JumpDynamics.StepResult r1 = JumpDynamics.step(P, w, player(), s, JumpDynamics.TickInput.NONE, 10);
        assertTrue(r1.ok());
        assertFalse(r1.state().onGround(), "a resting body with vy=0 has no vertical collision in its first tick");
        JumpDynamics.StepResult r = JumpDynamics.step(P, w, player(), r1.state(), JumpDynamics.TickInput.NONE, 10);
        assertTrue(r.ok());
        assertTrue(r.state().onGround());
        assertEquals(0.5, r.state().position().x(), EPS);
        assertEquals(0.5, r.state().position().z(), EPS);
        assertEquals(Phase21Fixture.FLOOR_TOP, r.state().position().y(), 1e-6);
        assertTrue(r.state().velocity().y() < 0, "standing keeps a small downward velocity like vanilla");
    }

    @Test void walkingConvergesToVanillaSteadySpeed() {
        CollisionWorld w = flat();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        double lastDx = 0;
        for (int i = 0; i < 15; i++) {
            JumpDynamics.StepResult r = JumpDynamics.step(P, w, player(), s, JumpDynamics.TickInput.FORWARD, 10);
            assertTrue(r.ok());
            lastDx = r.state().position().z() - s.position().z();
            s = r.state();
        }
        // steady-state per-tick displacement = speed*inputScale/(1-f) = 0.098/(1-0.546) = 0.21586
        assertEquals(0.21586, lastDx, 1e-4);
        assertTrue(lastDx < 0.216, "never exceeds the vanilla 0.216 cap");
    }

    @Test void jumpFollowsDiscreteVanillaCurve() {
        CollisionWorld w = flat();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        JumpDynamics.Simulation sim = JumpDynamics.simulate(P, w, player(), s,
                JumpDynamics.TickInput.JUMP, 40, JumpDynamics.ON_LANDING);
        assertTrue(sim.supported());
        assertTrue(sim.stopped(), "must land");
        // tick 1: jump impulse 0.42 applied before the move, so the first displacement is 0.42
        assertEquals(0.42, sim.samples().get(1).position().y() - Phase21Fixture.FLOOR_TOP, 1e-6);
        // after the first tick gravity and drag give (0.42-0.08)*0.98 = 0.3332
        assertEquals(0.3332, sim.samples().get(1).velocity().y(), 1e-6);
        // apex
        double peak = 0;
        for (ActionTrajectory.Sample sample : sim.samples()) {
            peak = Math.max(peak, sample.position().y() - Phase21Fixture.FLOOR_TOP);
        }
        assertEquals(1.2522, peak, 1e-3);
        // landing tick: the body is on the ground again within 12 ticks
        assertEquals(12, sim.samples().size() - 1, "vanilla jump lands on tick 12");
        assertTrue(sim.state().onGround());
        assertTrue(sim.state().velocity().y() < 0, "landing tick still has downward velocity in vanilla");
    }

    @Test void jumpDoesNotPassThroughCeiling() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, Phase21Fixture.FLOOR_TOP + 2.0, -2, 2, Phase21Fixture.FLOOR_TOP + 3.0, 2);
        CollisionWorld w = env.world();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        JumpDynamics.Simulation sim = JumpDynamics.simulate(P, w, player(), s,
                JumpDynamics.TickInput.JUMP, 40, JumpDynamics.ON_LANDING);
        assertTrue(sim.supported());
        assertTrue(sim.stopped());
        for (ActionTrajectory.Sample sample : sim.samples()) {
            assertTrue(sample.position().y() + 1.8 <= Phase21Fixture.FLOOR_TOP + 2.0 + 1e-6,
                    "head must stay below the ceiling");
        }
    }

    @Test void autoStepRisesOntoSlabAndFullBlock() {
        CollisionWorld w = flat();
        // slab at x 1..2, top y 64.5 (within stepHeight 0.6)
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 0.5, 20);
        CollisionWorld slabWorld = env.world();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        boolean stepped = false;
        for (int i = 0; i < 30; i++) {
            JumpDynamics.StepResult r = JumpDynamics.step(P, slabWorld, player(), s, JumpDynamics.TickInput.FORWARD, 10);
            assertTrue(r.ok());
            if (r.steppedUp()) stepped = true;
            s = r.state();
        }
        assertTrue(stepped, "walking into a slab must auto-step");
        assertEquals(Phase21Fixture.FLOOR_TOP + 0.5, s.position().y(), 1e-6);
        assertTrue(s.position().z() > 1.2, "the player moved onto the slab");
    }

    @Test void autoStepDoesNotClimbFullBlock() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 1.0, 2);
        CollisionWorld w = env.world();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        for (int i = 0; i < 30; i++) {
            JumpDynamics.StepResult r = JumpDynamics.step(P, w, player(), s, JumpDynamics.TickInput.FORWARD, 10);
            assertTrue(r.ok());
            s = r.state();
        }
        assertEquals(Phase21Fixture.FLOOR_TOP, s.position().y(), 1e-6, "a 1.0 block is above stepHeight");
        assertTrue(s.position().z() <= 1.0 - 0.3 + 1e-6, "blocked by the full block face");
    }

    @Test void jumpCanClimbOneBlock() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 1.0, 2);
        CollisionWorld w = env.world();
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        JumpDynamics.Simulation sim = JumpDynamics.simulate(P, w, player(), s,
                new JumpDynamics.TickInput(1, 0, true), 40, JumpDynamics.ON_LANDING);
        assertTrue(sim.supported());
        assertTrue(sim.stopped(), "must land on the block top");
        assertEquals(Phase21Fixture.FLOOR_TOP + 1.0, sim.state().position().y(), 1e-6);
        assertTrue(sim.state().position().z() > 1.0, "landed on top of the block");
    }

    @Test void fallFromThreeBlocksLandsOnFloor() {
        CollisionWorld w = flat();
        JumpDynamics.State air = new JumpDynamics.State(new Vector3(0.5, Phase21Fixture.FLOOR_TOP + 3.0, 0.5),
                Vector3.ZERO, false, 0f, false);
        JumpDynamics.Simulation sim = JumpDynamics.simulate(P, w, player(), air,
                JumpDynamics.TickInput.NONE, 40, JumpDynamics.ON_LANDING);
        assertTrue(sim.supported());
        assertTrue(sim.stopped());
        assertEquals(Phase21Fixture.FLOOR_TOP, sim.state().position().y(), 1e-6);
        assertTrue(sim.samples().size() - 1 <= 20, "a 3-block fall takes well under a second");
    }

    @Test void verifierAcceptsAValidJumpAndRejectsAClippedOne() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 1.0, 2);
        CollisionWorld w = env.world();
        MovementProfile profile = Phase21Fixture.profile(P);
        JumpDynamics.State s = Phase21Fixture.stand(0.5, 0.5);
        // PHASE-22: a macro action must genuinely come to rest; generate it with the real
        // generator (raw JumpDynamics.simulate stops on landing with residual horizontal speed).
        ActionGenerator.Result gen = new ActionGenerator(profile, w)
                .generate(s.position(), new Vector3(0.5, Phase21Fixture.FLOOR_TOP + 1.0, 1.5), true);
        assertTrue(gen.ok(), "jump onto the block must generate: " + gen.reason());
        assertEquals(ActionKind.JUMP, gen.action().kind());
        Action action = gen.action();
        ActionTrajectoryVerifier verifier = new ActionTrajectoryVerifier(w, profile);
        assertTrue(verifier.verify(action).valid(), "the generated jump must verify");

        // tamper: push a mid-flight sample into the block volume -> collision must be detected
        List<ActionTrajectory.Sample> samples = new java.util.ArrayList<>(action.trajectory().samples());
        int midIndex = Math.min(4, samples.size() - 2);
        ActionTrajectory.Sample mid = samples.get(midIndex);
        samples.set(midIndex, new ActionTrajectory.Sample(mid.tick(),
                new Vector3(0.5, Phase21Fixture.FLOOR_TOP + 0.5, 1.5),
                mid.velocity(), mid.onGround(), mid.control()));
        Action bad = new Action(ActionKind.JUMP, action.start(), action.end(), action.ticks(),
                action.initialVelocity(), action.terminalVelocity(), MotionState.GROUNDED, MotionState.GROUNDED,
                new ActionTrajectory(samples), action.params(), 1.0);
        ActionTrajectoryVerifier.Result r = verifier.verify(bad);
        assertFalse(r.valid(), "a tampered trajectory must be rejected");
    }

    @Test void verifierRejectsMissingSupportAtLanding() {
        MovementProfile profile = Phase21Fixture.profile(P);
        // floor only covers z <= 0.2; jumping forward leaves the floor and there is nothing below
        Phase21Fixture.Env gap = new Phase21Fixture.Env();
        gap.box(-8, Phase21Fixture.FLOOR_TOP - 1, -8, 8, Phase21Fixture.FLOOR_TOP, 0.2);
        CollisionWorld gw = gap.world();
        JumpDynamics.State s = new JumpDynamics.State(new Vector3(0.5, Phase21Fixture.FLOOR_TOP, 0.0),
                Vector3.ZERO, true, 0f, false);
        JumpDynamics.Simulation sim = JumpDynamics.simulate(P, gw, player(), s,
                new JumpDynamics.TickInput(1, 0, true), 12, JumpDynamics.afterTicks(12));
        assertTrue(sim.supported());
        Vector3 end = sim.samples().get(sim.samples().size() - 1).position();
        assertTrue(end.z() > 0.5, "the jump moved past the floor edge");
        Action action = new Action(ActionKind.JUMP, s.position(), end, sim.samples().size() - 1,
                sim.samples().get(0).velocity(), sim.samples().get(sim.samples().size() - 1).velocity(),
                MotionState.GROUNDED, MotionState.GROUNDED,
                new ActionTrajectory(sim.samples()), Map.of(), 1.0);
        ActionTrajectoryVerifier.Result r = new ActionTrajectoryVerifier(gw, profile).verify(action);
        assertFalse(r.valid(), "landing over a gap has no support and must be rejected");
    }
}
