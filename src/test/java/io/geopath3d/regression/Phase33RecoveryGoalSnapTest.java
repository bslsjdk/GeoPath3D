package io.geopath3d.regression;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-33: Phase23 recovery replanning in real run 51823153983 failed with
 * "no time-expanded path within budget (unsupported=193049 ... expanded=12000 states=85819)"
 * for the stone_to_ice_replan / feet_material_change / refresh_during_planning / replan_arrive
 * scenarios. Pure-JVM reproduction with the real compact planner and the real recovery
 * snapshot region showed the cause: the dynamic action lattice is start-relative and each
 * action may stop slightly short/over its 1-block target, so the player's off-grid rest
 * position after braking leaves the requested goal (the original path's goal) outside the
 * 0.35 arrival radius of every lattice node; the search then exhausts its budget.
 *
 * Fix (adapter-level, A* / SIPP state space and planner optimality unchanged): when the dynamic
 * recovery plan fails with "no time-expanded path", FabricRuntimeRecovery retries once with
 * the goal snapped to the current start's lattice. This test proves the snapped goal is
 * reachable from the previously failing starts and stays within 0.6 blocks of the original
 * goal, and that the unsnapped goal really is the failure mode being worked around.
 */
class Phase33RecoveryGoalSnapTest {
    private static final double F = 64.0;
    private static final double GOAL_X = 4.022;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    // Off-grid rest positions observed/derived for the failing recovery scenarios.
    private static final double[] STONE_STARTS = {0.15, 0.20, 0.25, 0.30, 0.35, 0.40};
    private static final double[] ICE_STARTS = {0.30, 0.35};

    private static EnvironmentSnapshot arena(boolean iceAt3) {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -5; x <= 9; x++)
            for (int z = 32; z <= 41; z++) {
                objs.add(new CollisionObject(1000L + (x + 20) * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z),
                        (iceAt3 && x == 2 && z == 36) ? SurfaceProperties.of(0.98)
                                : SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 68; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-5, 60, 32, 10, 69, 42),
                new SurfacePropertyMap(surf));
    }

    private static CompactTemporalActionPlanner.Result plan(EnvironmentSnapshot snap,
                                                            double sx, double gx) {
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(sx, F, 36.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        var planner = new CompactTemporalActionPlanner(checker, prof, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                        12000, 60, 5, 0.2, true));
        return planner.plan(new Vector3(sx, F, 36.5), new Vector3(gx, F, 36.5), 1000, List.of(), 1900);
    }

    /** Mirrors FabricRuntimeRecovery: compensate the ~0.07/move lattice drift, then snap. */
    private static double snappedGoalX(double sx) {
        double dir = GOAL_X - sx;
        double len = Math.abs(dir);
        double bx = len > 1e-6 ? GOAL_X - 0.25 * dir / len : GOAL_X;
        return sx + Math.rint(bx - sx);
    }

    @Test
    void snappedGoalIsReachableFromTheFailingStoneStarts() {
        EnvironmentSnapshot stone = arena(false);
        for (double sx : STONE_STARTS) {
            double gx = snappedGoalX(sx);
            assertTrue(Math.abs(gx - GOAL_X) <= 0.75 + 1e-9, "snap stays within 0.75 blocks");
            var r = plan(stone, sx, gx);
            assertTrue(r.success(), "stone start " + sx + " snapped goal " + gx + ": " + r.reason());
            assertTrue(r.path().goal().distance(new Vector3(GOAL_X, F, 36.5)) <= 0.6,
                    "arrival stays within 0.6 blocks of the requested goal");
        }
    }

    @Test
    void snappedGoalIsReachableFromTheFailingIceStarts() {
        EnvironmentSnapshot ice = arena(true);
        for (double sx : ICE_STARTS) {
            var r = plan(ice, sx, snappedGoalX(sx));
            assertTrue(r.success(), "ice start " + sx + ": " + r.reason());
            assertTrue(r.path().goal().distance(new Vector3(GOAL_X, F, 36.5)) <= 0.6);
        }
    }

    @Test
    void unsnappedGoalIsTheFailureModeBeingWorkedAround() {
        EnvironmentSnapshot stone = arena(false);
        // Start 0.30: the unsnapped goal 4.022 falls outside the 0.35 radius of the drifted
        // lattice, so the planner exhausts its budget. If this ever starts succeeding, the
        // adapter retry is simply unused (harmless), but the regression test should be revisited.
        var r = plan(stone, 0.30, GOAL_X);
        assertFalse(r.success(), "expected the unsnapped off-grid goal to exhaust the budget: " + r.reason());
    }

    @Test
    void alignedStartStillReachesTheOriginalGoal() {
        EnvironmentSnapshot stone = arena(false);
        var r = plan(stone, -0.5, GOAL_X);
        assertTrue(r.success(), r.reason());
        assertTrue(r.stats().expanded() < 1000);
        assertTrue(r.path().goal().distance(new Vector3(GOAL_X, F, 36.5)) <= 0.35);
    }
}
