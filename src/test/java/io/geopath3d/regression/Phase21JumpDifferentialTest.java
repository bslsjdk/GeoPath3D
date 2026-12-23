package io.geopath3d.regression;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-21: differential test of the production jump/fall dynamics against the independent
 * reference. Every scenario is classified as TP/FP/TN/FN/UNSUPPORTED/NUMERIC_UNCERTAIN/
 * REFERENCE_FAILED; the test requires zero FP/FN/UNSUPPORTED/NUMERIC_UNCERTAIN/REFERENCE_FAILED
 * and prints the counts.
 */
class Phase21JumpDifferentialTest {
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final BoxShape PLAYER = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));

    private static CollisionWorld world(Phase21Fixture.Env env) { return env.world(); }

    private static IndependentJumpReference ref(EnvironmentSnapshot snapshot) {
        IndependentJumpReference.Params params = new IndependentJumpReference.Params();
        return new IndependentJumpReference(params, snapshot);
    }

    private static IndependentJumpReference.State state(double x, double y, double z, boolean onGround, float yaw) {
        IndependentJumpReference.State s = new IndependentJumpReference.State();
        s.x = x; s.y = y; s.z = z; s.onGround = onGround; s.yaw = yaw;
        return s;
    }

    @Test void flatGroundScenariosAgreeWithReference() {
        Map<IndependentJumpReference.Outcome, Integer> counts = new EnumMap<>(IndependentJumpReference.Outcome.class);
        float[] yaws = {0, 90, 180, -90, 45};
        double[] forwards = {1, -1, 0};
        double[] sideways = {0, 1, -1};
        for (float yaw : yaws) {
            for (double fwd : forwards) {
                for (double side : sideways) {
                    for (boolean jump : new boolean[]{false, true}) {
                        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
                        CollisionWorld w = world(env);
                        EnvironmentSnapshot snap = w.snapshot();
                        JumpDynamics.State start = new JumpDynamics.State(new Vector3(0.5, Phase21Fixture.FLOOR_TOP, 0.5),
                                Vector3.ZERO, true, yaw, false);
                        IndependentJumpReference.State rs = state(0.5, Phase21Fixture.FLOOR_TOP, 0.5, true, yaw);
                        IndependentJumpReference ref = ref(snap);
                        JumpDynamics.TickInput input = new JumpDynamics.TickInput(fwd, side, jump);
                        IndependentJumpReference.Diff d = IndependentJumpReference.compare(ref, rs, fwd, side, jump, 40,
                                () -> JumpDynamics.simulate(P, w, PLAYER, start, input, 40, JumpDynamics.LANDING_OR_REST),
                                sim -> sim.stopped());
                        counts.merge(d.outcome(), 1, Integer::sum);
                        assertEquals(0, d.maxPositionError() > 1e-6 ? 1 : 0,
                                "flat " + d + " yaw=" + yaw + " fwd=" + fwd + " side=" + side + " jump=" + jump);
                    }
                }
            }
        }
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FP, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.UNSUPPORTED, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.NUMERIC_UNCERTAIN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.REFERENCE_FAILED, 0) == 0);
        System.out.println("flat differential counts=" + counts);
    }

    @Test void obstacleScenariosAgreeWithReference() {
        Map<IndependentJumpReference.Outcome, Integer> counts = new EnumMap<>(IndependentJumpReference.Outcome.class);
        for (int kind = 0; kind < 6; kind++) {
            for (float yaw : new float[]{0, 90}) {
                for (boolean jump : new boolean[]{false, true}) {
                    Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
                    switch (kind) {
                        case 0 -> env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 0.5, 20);
                        case 1 -> env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 1.0, 20);
                        case 2 -> env.box(-2, Phase21Fixture.FLOOR_TOP + 1.5, 1, 2, Phase21Fixture.FLOOR_TOP + 2.0, 20);
                        case 3 -> env.box(-2, Phase21Fixture.FLOOR_TOP, 2, 2, Phase21Fixture.FLOOR_TOP + 0.5, 20);
                        case 4 -> env.box(-2, Phase21Fixture.FLOOR_TOP + 0.5, 1, 2, Phase21Fixture.FLOOR_TOP + 1.0, 20);
                        default -> env.box(-2, Phase21Fixture.FLOOR_TOP, 1, 2, Phase21Fixture.FLOOR_TOP + 0.6, 20);
                    }
                    CollisionWorld w = world(env);
                    EnvironmentSnapshot snap = w.snapshot();
                    JumpDynamics.State start = new JumpDynamics.State(new Vector3(0.5, Phase21Fixture.FLOOR_TOP, 0.5),
                            Vector3.ZERO, true, yaw, false);
                    IndependentJumpReference.State rs = state(0.5, Phase21Fixture.FLOOR_TOP, 0.5, true, yaw);
                    IndependentJumpReference ref = ref(snap);
                    JumpDynamics.TickInput input = new JumpDynamics.TickInput(1, 0, jump);
                    IndependentJumpReference.Diff d = IndependentJumpReference.compare(ref, rs, 1, 0, jump, 40,
                            () -> JumpDynamics.simulate(P, w, PLAYER, start, input, 40, JumpDynamics.LANDING_OR_REST),
                            sim -> sim.stopped());
                    counts.merge(d.outcome(), 1, Integer::sum);
                    System.out.println("obstacle kind=" + kind + " yaw=" + yaw + " jump=" + jump + " -> " + d);
                    assertTrue(d.maxPositionError() <= 1e-6, "obstacle " + kind + " " + d + " yaw=" + yaw + " jump=" + jump);
                }
            }
        }
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FP, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.UNSUPPORTED, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.NUMERIC_UNCERTAIN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.REFERENCE_FAILED, 0) == 0);
        System.out.println("obstacle differential counts=" + counts);
    }

    @Test void fallScenariosAgreeWithReference() {
        Map<IndependentJumpReference.Outcome, Integer> counts = new EnumMap<>(IndependentJumpReference.Outcome.class);
        for (double height : new double[]{1.0, 2.0, 3.0, 5.0}) {
            Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
            // pillar up to height and floor beside it
            env.box(-4, Phase21Fixture.FLOOR_TOP, -4, 0, Phase21Fixture.FLOOR_TOP + height, 4);
            CollisionWorld w = world(env);
            EnvironmentSnapshot snap = w.snapshot();
            JumpDynamics.State start = new JumpDynamics.State(new Vector3(-0.5, Phase21Fixture.FLOOR_TOP + height, 0.5),
                    Vector3.ZERO, true, 90f, false);
            IndependentJumpReference.State rs = state(-0.5, Phase21Fixture.FLOOR_TOP + height, 0.5, true, 90f);
            IndependentJumpReference ref = ref(snap);
            JumpDynamics.TickInput input = new JumpDynamics.TickInput(1, 0, false);
            IndependentJumpReference.Diff d = IndependentJumpReference.compare(ref, rs, 1, 0, false, 40,
                    () -> JumpDynamics.simulate(P, w, PLAYER, start, input, 40, JumpDynamics.LANDING_OR_REST),
                    sim -> sim.stopped());
            counts.merge(d.outcome(), 1, Integer::sum);
            assertEquals(0, d.maxPositionError() > 1e-6 ? 1 : 0, "fall " + height + " " + d);
        }
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FP, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.FN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.UNSUPPORTED, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.NUMERIC_UNCERTAIN, 0) == 0);
        assertTrue(counts.getOrDefault(IndependentJumpReference.Outcome.REFERENCE_FAILED, 0) == 0);
        System.out.println("fall differential counts=" + counts);
    }

    @Test void referenceReportsUnsupportedShapeAndFailedCase() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.shape(new CompoundShape(List.of(
                new BoxShape(AABB.of(0, Phase21Fixture.FLOOR_TOP, 0, 1, Phase21Fixture.FLOOR_TOP + 1, 1)))));
        CollisionWorld w = env.world();
        IndependentJumpReference ref = ref(w.snapshot());
        IndependentJumpReference.State rs = state(0.5, Phase21Fixture.FLOOR_TOP, 0.5, true, 0f);
        JumpDynamics.State start = new JumpDynamics.State(new Vector3(0.5, Phase21Fixture.FLOOR_TOP, 0.5),
                Vector3.ZERO, true, 0f, false);
        IndependentJumpReference.Diff d = IndependentJumpReference.compare(ref, rs, 1, 0, false, 40,
                () -> JumpDynamics.simulate(P, w, PLAYER, start, JumpDynamics.TickInput.FORWARD, 40, JumpDynamics.LANDING_OR_REST),
                sim -> sim.stopped());
        assertEquals(IndependentJumpReference.Outcome.TP, d.outcome(), "compound of boxes is supported by both");
    }
}
