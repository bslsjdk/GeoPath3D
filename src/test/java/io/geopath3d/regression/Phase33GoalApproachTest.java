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
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-33: Phase23 recovery replanning (real run 51823153983) failed with
 * "no time-expanded path within budget (unsupported=193049 ... states=85819)" for the
 * stone_to_ice_replan / feet_material_change / refresh_during_planning / replan_arrive
 * scenarios. Root cause: the dynamic action lattice is start-relative and each action may
 * stop a little short/over its 1-block target; the player's real rest position after braking
 * is off-grid, so the requested goal (the original path's goal) can fall outside the 0.35
 * arrival radius of every lattice node and the search exhausts its budget.
 *
 * The fix adds a direct goal-approach edge (statically, support and dynamically checked like
 * any other edge). These tests prove the previously failing off-grid starts now reach the
 * goal in both the compact (production) and reference planners, while the goal is never
 * reported as reached from a node further than 0.35 without a real action.
 */
class Phase33GoalApproachTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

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

    private static CompactTemporalActionPlanner.Result compact(EnvironmentSnapshot snap,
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

    private static TemporalActionPlanner.Result reference(EnvironmentSnapshot snap,
                                                          double sx, double gx) {
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(sx, F, 36.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        var planner = new TemporalActionPlanner(checker, prof, snap,
                new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR,
                        12000, 60, 5, 0.2, true));
        return planner.plan(new Vector3(sx, F, 36.5), new Vector3(gx, F, 36.5), 1000, List.of(), 1900);
    }

    @Test
    void offGridRecoveryStartsReachTheGoalInCompactPlanner() {
        EnvironmentSnapshot ice = arena(true);
        EnvironmentSnapshot stone = arena(false);
        // Starts that exhausted the 12000-expansion budget before the goal-approach edge.
        for (double sx : new double[]{0.15, 0.20, 0.25, 0.30, 0.35, 0.40}) {
            var r = compact(stone, sx, 4.022);
            assertTrue(r.success(), "stone start " + sx + " must reach the goal: " + r.reason());
            assertTrue(r.path().goal().distance(new Vector3(4.022, F, 36.5)) <= 0.35,
                    "arrival within 0.35 of the requested goal");
        }
        for (double sx : new double[]{0.30, 0.35}) {
            var r = compact(ice, sx, 4.022);
            assertTrue(r.success(), "ice block start " + sx + " must reach the goal: " + r.reason());
            assertTrue(r.path().goal().distance(new Vector3(4.022, F, 36.5)) <= 0.35);
        }
    }

    @Test
    void referencePlannerHasTheSameGoalApproach() {
        EnvironmentSnapshot stone = arena(false);
        for (double sx : new double[]{0.15, 0.20, 0.25, 0.30, 0.35, 0.40}) {
            var r = reference(stone, sx, 4.022);
            assertTrue(r.success(), "reference start " + sx + " must reach the goal: " + r.reason());
            assertTrue(r.path().goal().distance(new Vector3(4.022, F, 36.5)) <= 0.35);
        }
    }

    @Test
    void alignedStartsStillUseTheNormalLattice() {
        EnvironmentSnapshot stone = arena(false);
        var r = compact(stone, -0.5, 4.022);
        assertTrue(r.success());
        assertTrue(r.stats().expanded() < 1000, "aligned start must not explode the search: " + r.stats().expanded());
    }

    @Test
    void goalApproachStillRespectsThePredictionWindow() {
        EnvironmentSnapshot stone = arena(false);
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.15, F, 36.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(stone), true);
        var checker = new ActionMotionChecker(new CollisionWorld(stone), prof, true);
        var planner = new CompactTemporalActionPlanner(checker, prof, stone,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                        12000, 60, 5, 0.2, true));
        // window ends 1 tick after planStart: no action can arrive, so no path may be claimed.
        var r = planner.plan(new Vector3(0.15, F, 36.5), new Vector3(4.022, F, 36.5), 1000, List.of(), 1001);
        assertFalse(r.success(), "goal approach must never exceed the prediction window");
    }
}
