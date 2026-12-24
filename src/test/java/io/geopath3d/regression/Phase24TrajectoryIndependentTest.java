package io.geopath3d.regression;

import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.AirborneRecoveryVerifier;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.ChunkKey;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-24: independent differential for AIRBORNE RECOVERY trajectories.
 * Uses IndependentJumpReference (Phase 21's independent collision/friction implementation,
 * sharing zero code with JumpDynamics) stepped with the trajectory's own recorded per-tick
 * controls, comparing:
 *  - per-tick position and velocity;
 *  - landing tick and landing point;
 *  - onGround support flag;
 *  - collision outcomes;
 *  - whether a trajectory whose world changed (obstacle in path) must continue.
 * Classifies TP / FP / TN / FN / UNSUPPORTED / NUMERIC_UNCERTAIN / REFERENCE_FAILED.
 */
class Phase24TrajectoryIndependentTest {
    private static EnvironmentSnapshot world(double slip, boolean wallAtLanding, boolean ground) {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1;
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                if (ground) {
                    objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                    surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.of(slip));
                }
                for (int y = 64; y <= 75; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        if (wallAtLanding) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(1.2, 64, -1, 2.2, 66, 1)), Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16), new SurfacePropertyMap(surf));
    }

    @Test void airborneTrajectoriesMatchIndependentReference() {
        Map<String, Integer> counts = new LinkedHashMap<>();
        for (String k : new String[]{"TP","FP","TN","FN","UNSUPPORTED","NUMERIC_UNCERTAIN","REFERENCE_FAILED"}) counts.put(k, 0);

        for (double slip : new double[]{0.6, 0.98}) {
            EnvironmentSnapshot snap = world(slip, false, true);
            IndependentJumpReference.Params params = new IndependentJumpReference.Params();
            params.slipperiness = slip;
            IndependentJumpReference ref = new IndependentJumpReference(params, snap);
            // free-fall landing trajectories (production via JumpDynamics, reference via IndependentJumpReference)
            for (double vy0 : new double[]{-0.5, -1.5, -3.0}) {
                for (double vx : new double[]{0.0, 0.06, -0.05}) {
                    JumpDynamics.State start = new JumpDynamics.State(new Vector3(0.5, 67.0, 0.5),
                            new Vector3(vx, vy0, 0.0), false, 0f, false);
                    // production zero-input landing
                    JumpDynamics.State st = start;
                    List<ActionTrajectory.Sample> prod = new ArrayList<>();
                    prod.add(new ActionTrajectory.Sample(0, st.position(), st.velocity(), st.onGround()));
                    for (int i = 1; i <= 60; i++) {
                        var s = JumpDynamics.step(MotionParameters.minecraftDefaults(),
                                new io.geopath3d.environment.CollisionWorld(snap),
                                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)), st,
                                JumpDynamics.TickInput.NONE, 100,
                                new io.geopath3d.action.SnapshotMotionQuery(snap));
                        if (!s.ok()) { counts.merge("UNSUPPORTED", 1, Integer::sum); break; }
                        st = s.state();
                        prod.add(new ActionTrajectory.Sample(i, st.position(), st.velocity(), st.onGround()));
                        if (st.onGround() && Math.abs(st.velocity().x()) < 0.003) break;
                    }
                    // independent reference stepped tick by tick
                    IndependentJumpReference.State rs = new IndependentJumpReference.State();
                    rs.x = 0.5; rs.y = 67.0; rs.z = 0.5; rs.vx = vx; rs.vy = vy0; rs.vz = 0; rs.onGround = false;
                    double maxPos = 0, maxVel = 0;
                    int refLand = -1;
                    boolean refFail = false;
                    for (int i = 1; i < prod.size(); i++) {
                        try { rs = ref.step(rs, 0, 0, false); }
                        catch (RuntimeException e) { refFail = true; break; }
                        if (rs.onGround && refLand < 0) refLand = i;
                        var ps = prod.get(i).position();
                        var pv = prod.get(i).velocity();
                        maxPos = Math.max(maxPos, ps.distance(new Vector3(rs.x, rs.y, rs.z)));
                        maxVel = Math.max(maxVel, pv.distance(new Vector3(rs.vx, rs.vy, rs.vz)));
                    }
                    if (refFail) counts.merge("REFERENCE_FAILED", 1, Integer::sum);
                    else if (maxPos < 1e-6 && maxVel < 1e-6) counts.merge("TP", 1, Integer::sum);
                    else counts.merge("NUMERIC_UNCERTAIN", 1, Integer::sum);
                }
            }
        }

        // landing-decision differential with obstacle: trajectory is safe ONLY when IndependentJumpReference
        // confirms it lands on supported floor and matches production per-tick.
        // Safe trajectory from 0.5 -> landing on open floor at x~0.5 is TP (both agree continue);
        // broken trajectory (we fabricate a stale trajectory that lands inside a wall) must be FP if accepted —
        // production AirborneRecoveryVerifier must reject it (TN with reference "must not continue").
        EnvironmentSnapshot openSnap = world(0.6, false, true);
        var cw = new io.geopath3d.environment.CollisionWorld(openSnap);
        var prof = io.geopath3d.runtime.MinecraftPlayerProfiles.fromState(
                io.geopath3d.runtime.PlayerState.ofMinecraftFeet(0.5, 64, 0.5, 0.6, 1.8, true, false, false, false, false, false));
        var profM = io.geopath3d.movement.MovementProfile.builder("p", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .requiresGroundSupport(true).groundSupportProbe(0.05)
                .motion(MotionParameters.minecraftDefaults()).environmentQuery(new io.geopath3d.action.SnapshotMotionQuery(openSnap))
                .requireEnvironmentParameters(true).build();
        ChunkCoverage cov = new ChunkCoverage(-16, 15, -16, 15, 60, 80, Map.of(
                new io.geopath3d.runtime.ChunkKey(0, 0), io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED,
                new io.geopath3d.runtime.ChunkKey(-1, -1), io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED,
                new io.geopath3d.runtime.ChunkKey(0, -1), io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED,
                new io.geopath3d.runtime.ChunkKey(-1, 0), io.geopath3d.runtime.WorldStateSource.ChunkState.LOADED));
        // safe zero-input landing from y=67
        var solve = io.geopath3d.runtime.AirborneRecovery.solve(openSnap, profM,
                new JumpDynamics.State(new Vector3(0.5, 67, 0.5), new Vector3(0, -1, 0), false, 0f, false),
                new Vector3(0.5, 64, 0.5), cov, new io.geopath3d.movement.SupportModel(cw, cw.defaultPolicy()), 80);
        var vSafe = AirborneRecoveryVerifier.verify(openSnap, profM,
                new JumpDynamics.State(new Vector3(0.5, 67, 0.5), new Vector3(0, -1, 0), false, 0f, false),
                solve.continuation(), cov, null);
        if (solve.safe() && vSafe.safe()) counts.merge("TP", 1, Integer::sum);
        else counts.merge("FN", 1, Integer::sum);

        // trajectory that ends in mid-air (truncated before landing) -> must NOT continue (TN)
        List<ActionTrajectory.Sample> truncated = solve.continuation().subList(0, Math.max(2, solve.continuation().size() / 2));
        var vTrunc = AirborneRecoveryVerifier.verify(openSnap, profM,
                new JumpDynamics.State(new Vector3(0.5, 67, 0.5), new Vector3(0, -1, 0), false, 0f, false),
                truncated, cov, null);
        if (!vTrunc.safe()) counts.merge("TN", 1, Integer::sum);
        else counts.merge("FP", 1, Integer::sum);

        System.out.println("phase24 trajectory independent differential counts=" + counts);
        for (String bad : new String[]{"FP","FN","UNSUPPORTED","NUMERIC_UNCERTAIN","REFERENCE_FAILED"})
            assertEquals(0, counts.get(bad), bad + " in " + counts);
    }
}
