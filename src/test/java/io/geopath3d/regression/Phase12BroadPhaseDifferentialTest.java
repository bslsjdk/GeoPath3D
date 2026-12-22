package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-12: 1000-scene broad-phase no-miss differential (broad phase must not exclude a hit). */
class Phase12BroadPhaseDifferentialTest {
    private static final AABB B = AABB.of(0,-3,0,30,10,30);
    private static final long SEED = 20261222L;

    @Test void thousandScenesNoBroadPhaseMiss() {
        Random rnd = new Random(SEED);
        int excludedButWouldHit = 0, withHit = 0;
        for (int i = 0; i < 1000; i++) {
            // random trajectory: constant velocity or constant accel, random clearance/shape
            Vector3 p0 = new Vector3(rnd.nextDouble()*5, rnd.nextDouble()*2, rnd.nextDouble()*5);
            Vector3 v0 = new Vector3(rnd.nextDouble()*4, rnd.nextDouble()*2-1, rnd.nextDouble()*4);
            boolean accel = rnd.nextBoolean();
            Vector3 a = accel ? new Vector3(rnd.nextDouble()*3-1.5, rnd.nextDouble()*2-1, rnd.nextDouble()*3-1.5) : Vector3.ZERO;
            double T = 0.5 + rnd.nextDouble()*2;
            TrajectorySegment seg = accel
                    ? TrajectorySegment.constantAcceleration(p0, v0, a, 0, T)
                    : TrajectorySegment.constantVelocity(p0, v0, 0, T);
            // speed guard: keep within a generous vmax
            if (seg.v1().length() > 30) continue;
            Trajectory traj = Trajectory.ofSegments(List.of(seg), null, false, null);
            double clearance = rnd.nextDouble()*1.5;
            Shape3D agent = rnd.nextBoolean() ? new Sphere(0.2+rnd.nextDouble()*0.5)
                    : new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3));

            // random obstacles: place one NEAR the true curve midpoint to force potential hits
            List<DynamicObstacle> obs = new ArrayList<>();
            Vector3 mid = seg.positionAt(T/2);
            obs.add(new ConstantVelocityObstacle(1, new Sphere(0.2+rnd.nextDouble()*0.6),
                    Transform3D.translation(mid.add(new Vector3(rnd.nextDouble()*2-1, rnd.nextDouble()*2-1, rnd.nextDouble()*2-1))),
                    Vector3.ZERO, 0, 10, 0));
            for (int k = 2; k <= 6; k++) {
                obs.add(new ConstantVelocityObstacle(k, new Sphere(0.3),
                        Transform3D.translation(new Vector3(rnd.nextDouble()*30, rnd.nextDouble()*9, rnd.nextDouble()*30)),
                        Vector3.ZERO, 0, 10, 0));
            }
            EnvironmentSnapshot stat = new EnvironmentSnapshot(1, List.of(), B);
            TemporalEnvironmentSnapshot env = new TemporalEnvironmentSnapshot(stat, obs, 1, 0, 10);

            AABB swept = TemporalEnvironmentSnapshot.sweptBoundsOf(traj, agent, clearance, 0, T);
            if (swept == null) continue;
            List<DynamicObstacle> cands = env.candidatesOver(swept, 0, T);
            Set<Long> candIds = new HashSet<>();
            for (DynamicObstacle o : cands) candIds.add(o.id());

            // For each obstacle excluded by broad phase, check (using full narrow phase) whether it
            // would actually collide. If so -> a broad-phase miss.
            VelocityProfile loose = new VelocityProfile(100, 100, 100, Math.PI, 0);
            TrajectoryValidator tv = new TrajectoryValidator(loose, agent, clearance,
                    ContactPolicy.ALLOW_TOUCHING);
            for (DynamicObstacle o : obs) {
                if (candIds.contains(o.id())) continue;
                var full = tv.validate(traj, List.of(o), 0, T);
                if (!full.valid() && full.reason() != null && full.reason().contains("dynamic collision")) {
                    excludedButWouldHit++;
                }
            }
            // sanity: at least some scenes should have a genuine hit among candidates
            for (DynamicObstacle o : obs) {
                var full = tv.validate(traj, List.of(o), 0, T);
                if (!full.valid() && full.reason() != null && full.reason().contains("dynamic collision")) { withHit++; break; }
            }
        }
        assertEquals(0, excludedButWouldHit,
                "broad phase must never exclude an obstacle that would collide in narrow phase");
        assertTrue(withHit > 0, "need some genuine collision scenes for meaningful test");
    }
}
