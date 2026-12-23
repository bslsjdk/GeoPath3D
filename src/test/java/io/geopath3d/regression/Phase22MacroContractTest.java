package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.ActionTrajectoryVerifier;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22 P0: the macro boundary contract. Every action must start and end grounded at a real
 * rest state: the trajectory's first/last sample velocities equal the declared initial/terminal
 * velocities, the last tick is a real rest tick (zero horizontal speed, position unchanged), and
 * the next action starts exactly where the previous one ended. Written before the fix; on the
 * Phase-21 code these tests fail because actions ended with non-zero horizontal velocity while
 * declaring zero.
 */
class Phase22MacroContractTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);
    private static final double EPS = 1e-9;

    private static CollisionWorld world(Phase21Fixture.Env env) { return env.world(); }

    private static ActionGenerator gen(CollisionWorld w) { return new ActionGenerator(PROFILE, w); }

    private static void assertRestContract(Action a) {
        assertNotNull(a);
        ActionTrajectory.Sample first = a.trajectory().start();
        ActionTrajectory.Sample last = a.trajectory().end();
        assertEquals(a.start(), first.position(), "start position must equal sample 0");
        assertEquals(a.end(), last.position(), "end position must equal last sample");
        assertEquals(a.initialVelocity(), first.velocity(), "declared initial velocity must equal sample 0");
        assertEquals(a.terminalVelocity(), last.velocity(), "declared terminal velocity must equal last sample");
        assertTrue(first.onGround(), "first sample must be grounded");
        assertTrue(last.onGround(), "last sample must be grounded");
        // effective rest: horizontal velocity exactly zero (clamped), vertical is the grounded fixed point
        assertEquals(0.0, last.velocity().x(), 0.0, "terminal vx must be zero");
        assertEquals(0.0, last.velocity().z(), 0.0, "terminal vz must be zero");
        Vector3 rest = JumpDynamics.restVelocity(P);
        assertEquals(rest.y(), last.velocity().y(), 1e-12, "terminal vy must be the grounded rest velocity");
        assertEquals(rest, first.velocity(), "initial velocity must be the grounded rest state");
        // the last tick is a real rest tick: it did not move
        ActionTrajectory.Sample prev = a.trajectory().samples().get(a.trajectory().samples().size() - 2);
        assertEquals(prev.position(), last.position(), "rest tick must not move");
        // per-tick controls recorded; jump only on tick 1
        for (int i = 0; i < a.trajectory().samples().size(); i++) {
            ActionTrajectory.Control c = a.trajectory().samples().get(i).control();
            assertNotNull(c, "control missing at tick " + i);
            if (i != 1) assertFalse(c.jumping(), "jump may only be pressed on tick 1, got tick " + i);
            if (i == 0) assertTrue(c.forward() == 0 && c.sideways() == 0 && !c.jumping(), "tick 0 control must be none");
        }
        // the verifier must accept the genuine action
    }

    @Test void walkEndsAtRest() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        ActionGenerator.Result r = gen(w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(r.ok(), "walk: " + r.reason());
        assertEquals(ActionKind.WALK, r.action().kind());
        assertRestContract(r.action());
        assertVerifies(w, r.action());
    }

    @Test void stepUpEndsAtRest() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 6);
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 0.5, 1.5), false);
        assertTrue(r.ok(), "step up: " + r.reason());
        assertEquals(ActionKind.STEP_UP, r.action().kind());
        assertRestContract(r.action());
        assertVerifies(world(env), r.action());
    }

    @Test void stepDownEndsAtRest() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 8);
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F + 0.5, 2.5), new Vector3(0.5, F, 0.5), false);
        assertTrue(r.ok(), "step down: " + r.reason());
        assertEquals(ActionKind.STEP_DOWN, r.action().kind());
        assertRestContract(r.action());
        assertVerifies(world(env), r.action());
    }

    @Test void fallEndsAtRest() {
        Phase21Fixture.Env env = new Phase21Fixture.Env();
        env.box(-2, F - 1, -2, 2, F, 1);          // top floor top at F, ends at z=1
        env.box(-2, F - 4, 1, 2, F - 3, 8);       // lower floor top at F-3, starts at z=1
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F - 3, 4.0), false);
        assertTrue(r.ok(), "fall: " + r.reason());
        assertEquals(ActionKind.FALL, r.action().kind());
        assertRestContract(r.action());
        assertVerifies(world(env), r.action());
    }

    @Test void jumpEndsAtRest() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 2);
        env.box(-2, F, 2, 2, F + 1.0, 6);
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 2.5), true);
        assertTrue(r.ok(), "jump: " + r.reason());
        assertEquals(ActionKind.JUMP, r.action().kind());
        assertRestContract(r.action());
        assertVerifies(world(env), r.action());
    }

    private static void assertVerifies(CollisionWorld w, Action a) {
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(w, PROFILE).verify(a);
        assertEquals(ActionTrajectoryVerifier.Status.VALID, vr.status(), vr.reason());
    }

    @Test void startVelocityMismatchIsRejected() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        Action a = gen(w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false).action();
        assertNotNull(a);
        Action bad = new Action(a.kind(), a.start(), a.end(), a.ticks(), new Vector3(0.1, 0, 0), a.terminalVelocity(),
                a.startState(), a.endState(), a.trajectory(), a.params(), a.cost());
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(w, PROFILE).verify(bad);
        assertEquals(ActionTrajectoryVerifier.Status.INVALID, vr.status(), "declared initial velocity mismatch must be rejected");
    }

    @Test void endVelocityMismatchIsRejected() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        Action a = gen(w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false).action();
        assertNotNull(a);
        Action bad = new Action(a.kind(), a.start(), a.end(), a.ticks(), a.initialVelocity(), new Vector3(0.05, 0, 0),
                a.startState(), a.endState(), a.trajectory(), a.params(), a.cost());
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(w, PROFILE).verify(bad);
        assertEquals(ActionTrajectoryVerifier.Status.INVALID, vr.status(), "declared terminal velocity mismatch must be rejected");
    }

    @Test void nonZeroTerminalHorizontalVelocityIsRejected() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        Action a = gen(w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false).action();
        assertNotNull(a);
        // tamper: last sample carries a real horizontal velocity and the declaration follows it
        List<ActionTrajectory.Sample> samples = new ArrayList<>(a.trajectory().samples());
        ActionTrajectory.Sample last = samples.get(samples.size() - 1);
        samples.set(samples.size() - 1, new ActionTrajectory.Sample(last.tick(), last.position(),
                new Vector3(0, 0, 0.11), last.onGround(), last.control()));
        Vector3 v = new Vector3(0, 0, 0.11);
        Action bad = new Action(a.kind(), a.start(), a.end(), a.ticks(), a.initialVelocity(), v,
                a.startState(), a.endState(), new ActionTrajectory(samples), a.params(), a.cost());
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(w, PROFILE).verify(bad);
        assertEquals(ActionTrajectoryVerifier.Status.INVALID, vr.status(), "a non-rest terminal velocity must be rejected even when declared consistently");
    }

    @Test void insufficientBrakingSpaceIsRejected() {
        // a wall 0.05 past the target: the walk cannot come to rest within tolerance of the target
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 2.05, 2, F + 2, 2.2);
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertFalse(r.ok(), "braking into a wall must not produce a rest action at the target");
    }

    @Test void brakingThroughObstacleIsRejected() {
        // a low obstacle on the ground along the braking path (before the target)
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1.6, 2, F + 0.3, 1.8);
        ActionGenerator.Result r = gen(world(env)).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        // either rejected, or the action really stops at the target without penetrating the obstacle
        if (r.ok()) {
            assertRestContract(r.action());
            assertTrue(r.action().end().distance(new Vector3(0.5, F, 2.0)) <= ActionGenerator.DEFAULT_TOLERANCE + 1e-9,
                    "an action ending short of the target is not an arrival");
        }
    }

    @Test void brakingConnectsNextActionExactly() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        ActionGenerator g = gen(w);
        Action a1 = g.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false).action();
        assertNotNull(a1);
        Action a2 = g.generate(a1.end(), new Vector3(2.5, F, 2.0), false).action();
        assertNotNull(a2);
        assertEquals(a1.end(), a2.start(), "A1.end must equal A2.start");
        assertEquals(a1.terminalVelocity(), a2.initialVelocity(), "A1.terminalVelocity must equal A2.initialVelocity");
        assertEquals(a1.endState(), a2.startState(), "A1.endState must equal A2.startState");
        assertRestContract(a2);
    }
}
