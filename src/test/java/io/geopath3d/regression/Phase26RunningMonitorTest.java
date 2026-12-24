package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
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
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.ObservationResult;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P0-4: RUNNING-state dynamic monitor. Every tick the remaining part of the current
 * action macro must be re-validated against the latest dynamic observations. Any risk
 * (entity entering the remaining trajectory, expired prediction, UNKNOWN model inside the
 * corridor, teleport, stale revision, observation failure) must block the old control BEFORE
 * it is applied again.
 */
class Phase26RunningMonitorTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot floor() {
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static Action walk(EnvironmentSnapshot snap, Vector3 to) {
        var p = profile(snap);
        return new ActionGenerator(p, new CollisionWorld(snap)).generate(new Vector3(0.5, F, 0.5), to, false).action();
    }

    private static DynamicObstacle parked(long id, double x, double z, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), Vector3.ZERO, from, to, 0.0);
    }

    @Test void parkedObstacleInRemainingTrajectoryIsRisk() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        // obstacle sits at x=2.5 on the remaining walk path, visible from tick 0
        var r = monitor.check(walk, 0, 0, 400, prof, List.of(parked(1, 2.5, 0.5, 0, 400)));
        assertTrue(r.risk(), "entity on remaining trajectory must be risk: " + r.reason());
    }

    @Test void obstacleAheadInTrajectoryNotYetReachedIsStillRisk() {
        // The whole remaining action must be checked, not just the current tick's position
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        var r = monitor.check(walk, 2, 2, 400, prof, List.of(parked(1, 3.0, 0.5, 0, 400)));
        assertTrue(r.risk(), "obstacle later in the remaining trajectory is still risk");
    }

    @Test void obstacleBehindCurrentProgressIsNotRisk() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        // obstacle at x=0.6, already passed by actionTick=8 (player ~x=1.4)
        var r = monitor.check(walk, 8, 8, 400, prof, List.of(parked(1, 0.6, 0.5, 0, 400)));
        assertFalse(r.risk(), "passed obstacle must not trigger risk: " + r.reason());
    }

    @Test void emptyObstaclesNoRisk() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        assertFalse(monitor.check(walk, 0, 0, 400, prof, List.of()).risk());
    }

    @Test void unknownMotionInCorridorIsRiskAndFarUnknownIsNot() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        EntityObservation near = EntityObservation.unknownMotion(9, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(2.5, F, 0.5), Vector3.ZERO, 0, "w", "overworld");
        EntityObservation far = EntityObservation.unknownMotion(10, "zombie",
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                new Vector3(20.0, F, 20.0), Vector3.ZERO, 0, "w", "overworld");
        var obs = new ArrayList<DynamicObstacle>();
        obs.addAll(DynamicAdapter.obstacles(List.of(near), "w", "overworld", 0));
        assertTrue(monitor.check(walk, 0, 0, 400, prof, obs).risk(), "UNKNOWN in corridor is risk");
        var obsFar = new ArrayList<DynamicObstacle>();
        obsFar.addAll(DynamicAdapter.obstacles(List.of(far), "w", "overworld", 0));
        assertFalse(monitor.check(walk, 0, 0, 400, prof, obsFar).risk(),
                "UNKNOWN far away must not trigger risk");
    }

    @Test void expiredPredictionIsRisk() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        DynamicObstacle expired = parked(1, 2.5, 0.5, 0, 5); // valid only until tick 5
        // at tick 10 the remaining trajectory extends past the obstacle window -> cannot prove safe
        var r = monitor.check(walk, 0, 10, 400, prof, List.of(expired));
        assertTrue(r.risk(), "expired prediction window must be risk");
    }

    @Test void observationOutcomeGateBlocksOnFailureExpiredMissing() {
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.notInitialized()),
                "not initialized blocks");
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.failed("boom")),
                "failed observation blocks");
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.expired(5, 3, "stale")),
                "expired observation blocks");
        assertFalse(RunningDynamicMonitor.observationBlocked(ObservationResult.noEntities(10, 4)),
                "successful empty observation is fine");
        assertFalse(RunningDynamicMonitor.observationBlocked(
                ObservationResult.withEntities(List.of(), 10, 4)), "successful with empty list is fine");
    }

    @Test void staleDynamicRevisionIsRisk() {
        var snap = floor();
        var prof = profile(snap);
        Action walk = walk(snap, new Vector3(3.5, F, 0.5));
        var monitor = new RunningDynamicMonitor(ContactPolicy.ALLOW_TOUCHING);
        var r = monitor.check(walk, 0, 0, 400, prof, List.of(), 5L, 6L);
        assertTrue(r.risk(), "stale dynamic revision must be risk: " + r.reason());
    }
}
