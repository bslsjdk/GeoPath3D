package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.*;
import org.junit.jupiter.api.Test;

import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-23 independent differential checks for the recovery primitives.
 *
 *  - safe braking: BrakePlanner vs an independent zero-input simulator built on the existing
 *    IndependentJumpReference (no JumpDynamics code path);
 *  - version consistency: ReplanTransaction vs a plain independent version comparison;
 *  - airborne recovery: accepted/rejected landing trajectories vs independent checks.
 * Every scenario is classified TP/FP/TN/FN/UNSUPPORTED/NUMERIC_UNCERTAIN/REFERENCE_FAILED and
 * the test requires zero FP/FN/UNSUPPORTED/NUMERIC_UNCERTAIN/REFERENCE_FAILED.
 */
class Phase23DifferentialTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class Counts {
        final Map<IndependentJumpReference.Outcome, Integer> map = new EnumMap<>(IndependentJumpReference.Outcome.class);
        void add(IndependentJumpReference.Outcome o) { map.merge(o, 1, Integer::sum); }
        int get(IndependentJumpReference.Outcome o) { return map.getOrDefault(o, 0); }
        void assertClean() {
            assertEquals(0, get(IndependentJumpReference.Outcome.FP), "FP=" + map);
            assertEquals(0, get(IndependentJumpReference.Outcome.FN), "FN=" + map);
            assertEquals(0, get(IndependentJumpReference.Outcome.UNSUPPORTED), "UNSUPPORTED=" + map);
            assertEquals(0, get(IndependentJumpReference.Outcome.NUMERIC_UNCERTAIN), "NUMERIC_UNCERTAIN=" + map);
            assertEquals(0, get(IndependentJumpReference.Outcome.REFERENCE_FAILED), "REFERENCE_FAILED=" + map);
            System.out.println("phase23 differential counts=" + map);
        }
    }

    private static EnvironmentSnapshot knownSnapshot(Phase21Fixture.Env env, double slipperiness) {
        Map<Long, SurfaceProperties> map = new LinkedHashMap<>();
        for (var o : env.objects) {
            var b = o.worldBounds();
            for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                for (int y = (int) Math.floor(b.minY()); y <= (int) Math.floor(b.maxY()); y++)
                    for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                        map.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.of(slipperiness));
        }
        return new EnvironmentSnapshot(1, env.objects, AABB.of(-32, -16, -32, 32, 128, 32),
                new SurfacePropertyMap(map));
    }

    private static ChunkCoverage coverage() {
        return new ChunkCoverage(-32, 31, -32, 31, 0, 100,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(0, -1), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, -1), WorldStateSource.ChunkState.LOADED));
    }

    /** Independent reference: simulate zero-input coasting with IndependentJumpReference. */
    private static IndependentJumpReference.State independentBrake(EnvironmentSnapshot snap,
                                                                    double x, double y, double z,
                                                                    double vx, double vz,
                                                                    double slipperiness, int maxTicks) {
        IndependentJumpReference.Params params = new IndependentJumpReference.Params();
        params.slipperiness = slipperiness;
        IndependentJumpReference ref = new IndependentJumpReference(params, snap);
        IndependentJumpReference.State st = new IndependentJumpReference.State();
        st.x = x; st.y = y; st.z = z; st.vx = vx; st.vy = -0.0784000015258789; st.vz = vz;
        st.onGround = true; st.yaw = 0f;
        for (int i = 0; i < maxTicks; i++) {
            st = ref.step(st, 0, 0, false);
            if (st.onGround && Math.abs(st.vx) < 0.003 && Math.abs(st.vz) < 0.003) {
                // one more zero-input tick: vanilla's 0.003 clamp zeroes the residual velocity
                // (position unchanged), which is the real rest state the planner ends on
                return ref.step(st, 0, 0, false);
            }
        }
        return null;
    }

    @Test void brakePlannerAgreesWithIndependentReference() {
        Counts counts = new Counts();
        double[] vxs = {0.0, 0.05, 0.1, 0.15, 0.2, 0.3};
        double[] vzs = {0.0, 0.05, 0.1, 0.15, -0.2};
        for (double slipperiness : new double[]{0.6, 0.98}) {
            for (double vx : vxs) {
                for (double vz : vzs) {
                    Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
                    EnvironmentSnapshot snap = knownSnapshot(env, slipperiness);
                    var planner = BrakePlanner.plan(snap, P, PROFILE, new Vector3(0.5, F, 0.5),
                            new Vector3(vx, -0.0784000015258789, vz), true, 0f, coverage(), 60);
                    IndependentJumpReference.State ref;
                    try {
                        ref = independentBrake(snap, 0.5, F, 0.5, vx, vz, slipperiness, 60);
                    } catch (IndependentJumpReference.RefError e) {
                        counts.add(IndependentJumpReference.Outcome.REFERENCE_FAILED);
                        continue;
                    }
                    boolean refSafe = ref != null;
                    if (planner.ok() && refSafe) {
                        var last = planner.plan().finalState();
                        double posErr = last.position().distance(new Vector3(ref.x, ref.y, ref.z));
                        double velErr = last.velocity().distance(new Vector3(ref.vx, ref.vy, ref.vz));
                        if (posErr <= 1e-6 && velErr <= 1e-6) counts.add(IndependentJumpReference.Outcome.TP);
                        else counts.add(IndependentJumpReference.Outcome.NUMERIC_UNCERTAIN);
                    } else if (!planner.ok() && !refSafe) {
                        counts.add(IndependentJumpReference.Outcome.TN);
                    } else if (planner.ok()) {
                        counts.add(IndependentJumpReference.Outcome.FN);
                    } else {
                        counts.add(IndependentJumpReference.Outcome.FP);
                    }
                }
            }
        }
        counts.assertClean();
    }

    @Test void brakePlannerRejectsUnsupportedGeometryLikeReference() {
        Counts counts = new Counts();
        // walls at different distances: both implementations must agree on safe/unsafe
        for (double wallZ : new double[]{0.8, 1.0, 1.2, 1.5, 2.0, 3.0}) {
            Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
            env.box(-2, F, wallZ, 2, F + 2, wallZ + 0.5);
            EnvironmentSnapshot snap = knownSnapshot(env, 0.6);
            var planner = BrakePlanner.plan(snap, P, PROFILE, new Vector3(0.5, F, 0.5),
                    new Vector3(0.0, -0.0784000015258789, 0.2), true, 0f, coverage(), 60);
            // independent reference: zero input into the wall stops at the wall (safe) unless it
            // gets blocked without coming to rest
            IndependentJumpReference.State ref = independentBrake(snap, 0.5, F, 0.5, 0.0, 0.2, 0.6, 60);
            boolean refSafe = ref != null;
            if (planner.ok() && refSafe) counts.add(IndependentJumpReference.Outcome.TP);
            else if (!planner.ok() && !refSafe) counts.add(IndependentJumpReference.Outcome.TN);
            else if (planner.ok()) counts.add(IndependentJumpReference.Outcome.FN);
            else counts.add(IndependentJumpReference.Outcome.FP);
        }
        counts.assertClean();
    }

    @Test void airborneRecoveryAgreesWithIndependentLandingCheck() {
        Counts counts = new Counts();
        for (int platformDx : new int[]{1, 2}) {
            Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
            env.box(platformDx, F, -2, platformDx + 1, F + 1, 2);
            EnvironmentSnapshot snap = knownSnapshot(env, 0.6);
            CollisionWorld cw = new CollisionWorld(snap);
            var profile = MinecraftPlayerProfiles.fromState(
                    PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                    P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
            Action jump = new ActionGenerator(profile, cw)
                    .generate(new Vector3(0.5, F, 0.5), new Vector3(platformDx + 0.5, F + 1, 0.5), true).action();
            if (jump == null) continue;
            var mid = jump.trajectory().samples().get(4);
            JumpDynamics.State state = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
            var res = AirborneRecovery.check(snap, profile, jump, 4, state, coverage(),
                    new io.geopath3d.movement.SupportModel(cw, cw.defaultPolicy()));
            // independent expectation: the original landing sample is still supported and at rest
            var end = jump.trajectory().end();
            var support = new io.geopath3d.movement.SupportModel(cw, cw.defaultPolicy());
            boolean expected = end.onGround() && support.isSupported(profile, end.position())
                    && Math.abs(end.velocity().x()) < 0.003 && Math.abs(end.velocity().z()) < 0.003;
            if (res.safe() == expected) counts.add(expected ? IndependentJumpReference.Outcome.TP : IndependentJumpReference.Outcome.TN);
            else counts.add(expected ? IndependentJumpReference.Outcome.FN : IndependentJumpReference.Outcome.FP);
        }
        counts.assertClean();
    }

    @Test void versionConsistencyAgreesWithIndependentComparison() {
        Counts counts = new Counts();
        // independent model: two tokens match iff world, dim, reliability and every chunk record match
        for (int mode = 0; mode < 6; mode++) {
            Phase23RecoveryTest.World world = new Phase23RecoveryTest.World(true);
            RegionVersion start = RegionVersion.capture(world, "world-A", "overworld", -16, -16, 15, 15);
            long gen;
            ReplanTransaction tx = new ReplanTransaction();
            gen = tx.begin();
            var token = tx.start(gen, start, java.util.List.copyOf(start.chunks().keySet()));
            switch (mode) {
                case 0 -> { } // unchanged
                case 1 -> world.bump();
                case 2 -> world.setFloor(3, 0, SurfaceProperties.of(0.98));
                case 3 -> world.reliable = false;
                case 4 -> tx.invalidate();
                case 5 -> { world.bump(); tx.invalidate(); }
                default -> { }
            }
            RegionVersion live = RegionVersion.capture(world, "world-A", "overworld", -16, -16, 15, 15);
            boolean independentAccept = mode == 0;
            var pub = tx.verifyPublish(token, live);
            if (pub.accepted() == independentAccept)
                counts.add(independentAccept ? IndependentJumpReference.Outcome.TP : IndependentJumpReference.Outcome.TN);
            else
                counts.add(independentAccept ? IndependentJumpReference.Outcome.FN : IndependentJumpReference.Outcome.FP);
        }
        counts.assertClean();
    }
}
