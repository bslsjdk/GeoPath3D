package io.geopath3d.api;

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
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Diagnostics regression for the time-expanded planner: a too-short prediction window must be
 * reported as horizonRejected (not silently blamed on the action checker), and the same plan
 * succeeds once the window covers the real arrival tick.
 */
class CompactPlannerDiagnosticsTest {
    private static final double F = 64.0;

    private static EnvironmentSnapshot flat() {
        List<CollisionObject> objs = new ArrayList<>();
        for (int x = -10; x <= 10; x++)
            for (int z = -10; z <= 10; z++)
                objs.add(new CollisionObject(objs.size() + 1,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
        Map<Long, SurfaceProperties> surf = new HashMap<>();
        for (int x = -10; x <= 10; x++)
            for (int z = -10; z <= 10; z++)
                for (int y = 62; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z),
                            y == 63 ? SurfaceProperties.defaultSurface() : SurfaceProperties.UNKNOWN);
        return new EnvironmentSnapshot(1, objs, AABB.of(-10, 63, -10, 11, 72, 11), new SurfacePropertyMap(surf));
    }

    private static CompactTemporalActionPlanner planner(EnvironmentSnapshot snap) {
        PlayerState p = PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
        MovementProfile prof = MinecraftPlayerProfiles.fromState(p, MotionParameters.minecraftDefaults(),
                new SnapshotMotionQuery(snap), true);
        ActionMotionChecker checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new CompactTemporalActionPlanner(checker, prof, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                        12000, 60, 5, 0.2, true));
    }

    @Test
    void shortPredictionWindowIsReportedAsHorizonRejectionAndLongWindowSucceeds() {
        EnvironmentSnapshot snap = flat();
        Vector3 start = new Vector3(0.5, F, 0.5), goal = new Vector3(4.5, F, 0.5);
        var shortPlan = planner(snap).plan(start, goal, 100L, List.of(), 100L + 20L);
        assertFalse(shortPlan.success());
        assertTrue(shortPlan.reason().contains("horizonRejected="), shortPlan.reason());
        int horizonRejected = Integer.parseInt(shortPlan.reason()
                .replaceAll(".*horizonRejected=(\\d+).*", "$1"));
        assertTrue(horizonRejected > 0, "too-short window must report horizon rejections: " + shortPlan.reason());
        assertTrue(shortPlan.reason().contains("firstEdgeReject="), shortPlan.reason());

        var longPlan = planner(snap).plan(start, goal, 100L, List.of(), 100L + 600L);
        assertTrue(longPlan.success(), longPlan.reason());
        assertTrue(longPlan.arrivalTick() > 100L + 20L,
                "the real arrival must exceed the too-short window: " + longPlan.arrivalTick());
        assertTrue(longPlan.timedPath() != null);
    }
}
