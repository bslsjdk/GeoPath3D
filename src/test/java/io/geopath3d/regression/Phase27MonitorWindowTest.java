package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.WaitAction;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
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
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27: RunningDynamicMonitor must not invert boundsOver range when nowTick < ob.validFrom().
 */
class Phase27MonitorWindowTest {
    @Test void futureObstacleDoesNotCauseInvertedRangeRisk() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -4; x <= 4; x++) for (int z = -4; z <= 4; z++) {
            objs.add(new CollisionObject(1000L + x * 40L + z, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
        }
        EnvironmentSnapshot snap = new EnvironmentSnapshot(1, objs, AABB.of(-4, 63, -4, 5, 70, 5), new SurfacePropertyMap(surf));
        MovementProfile prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, 64, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                io.geopath3d.action.MotionParameters.minecraftDefaults(),
                new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        Action wait = WaitAction.build(prof, new CollisionWorld(snap), new Vector3(0.5, 64, 0.5), 5);
        assertNotNull(wait);
        // obstacle valid from tick 100 (future relative to now=4493 case): window [100, 200], far away position
        DynamicObstacle future = new ConstantVelocityObstacle(99, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(3, 64, 3)), new Vector3(0, 0, -0.1), 100, 200, 0);
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        var v = monitor.check(wait, 0, 90, 300, prof, List.of(future));
        assertFalse(v.risk(), "future obstacle must not throw inverted boundsOver or report risk: " + v.reason());
    }
}
