package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.SippActionPlanner;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P1-4: SIPP correctness against a 1-tick-granularity time-expanded Dijkstra reference
 * over 100 randomized map/entity combinations, comparing arrival tick and the executability of
 * the full schedule (every step real, total duration == arrival, WAIT steps are real WAIT
 * actions). Narrow windows, wait boundaries and window-end boundaries are included.
 *
 * If SIPP and the reference disagree, the reference stays the runtime implementation.
 */
class Phase27SippDifferentialTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot map(long seed) {
        Random rnd = new Random(seed);
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -2; x <= 6; x++)
            for (int z = -2; z <= 2; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long id = 50000;
        if (seed % 2 == 1) {
            int x = 2, z = -1 + rnd.nextInt(3);
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 64, z, x + 1, 65, z + 1)),
                    Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -2, 7, 71, 3), new SurfacePropertyMap(surf));
    }

    private static List<DynamicObstacle> obstacles(long seed, long to) {
        Random rnd = new Random(seed * 31 + 7);
        double x = 1.5 + rnd.nextInt(2);
        double z = 1.0 + rnd.nextDouble() * 1.5;
        double vz = -(0.05 + rnd.nextDouble() * 0.12);
        return List.of(new ConstantVelocityObstacle(700000L, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, vz), 0, to, 0.0));
    }

    private static ActionMotionChecker checker(EnvironmentSnapshot snap) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        return new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
    }

    private static io.geopath3d.movement.MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
    }

    @Test void sippMatchesReferenceOn100RandomCombinations() {
        int compared = 0, agreed = 0, disagreed = 0, solvable = 0;
        List<String> failures = new ArrayList<>();
        for (long seed = 1; seed <= 100; seed++) {
            EnvironmentSnapshot snap = map(seed);
            long window = 30 + (seed % 3) * 10;
            List<DynamicObstacle> obs = obstacles(seed, window);
            var prof = profile(snap);
            var checker = checker(snap);
            var r = new TemporalActionPlanner(checker, prof, snap,
                    new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.DIJKSTRA, 1500, 30, 1, 0.2, true))
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(2.5, F, 0.5), 0, obs, window);
            var s = new SippActionPlanner(checker, prof, snap,
                    new SippActionPlanner.Config(1500, 30, 1, 0.2))
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(2.5, F, 0.5), 0, obs, window);
            compared++;
            if (r.success() == s.success()) {
                if (!r.success() || r.arrivalTick() == s.arrivalTick()) {
                    agreed++;
                    if (r.success()) {
                        solvable++;
                        assertExecutableSchedule(s.timedPath(), s.arrivalTick(), "seed " + seed);
                    }
                } else {
                    disagreed++;
                    failures.add("seed " + seed + " arrival ref=" + r.arrivalTick() + " sipp=" + s.arrivalTick());
                }
            } else {
                disagreed++;
                failures.add("seed " + seed + " ref=" + r.success() + "/" + r.arrivalTick()
                        + " sipp=" + s.success() + "/" + s.arrivalTick()
                        + " refR=" + r.reason() + " sippR=" + s.reason());
            }
        }
        assertTrue(compared >= 100, "must compare >=100 random combinations, got " + compared);
        assertEquals(0, disagreed, "SIPP and the 1-tick reference disagreed: " + failures);
        assertTrue(solvable >= 10, "need a meaningful number of solvable cases, got " + solvable);
    }

    private static void assertExecutableSchedule(TimedPath tp, long arrival, String label) {
        assertNotNull(tp, label + ": SIPP must return a timed schedule");
        assertEquals(arrival, tp.arrivalTick(), label);
        long t = 0;
        for (TimedPath.Step step : tp.steps()) {
            assertEquals(t, step.startTick(), label + " contiguous");
            assertTrue(step.ticks() > 0, label);
            assertNotNull(step.action(), label + " every step must carry a real action");
            if (step.waitStep()) assertEquals(ActionKind.WAIT, step.action().kind(), label);
            else assertNotEquals(ActionKind.WAIT, step.action().kind(), label);
            t += step.ticks();
        }
        assertEquals(arrival, t, label + ": schedule duration must equal arrival tick");
    }

    @Test void sippProducesExecutableWaitPathOnMovingBlocker() {
        EnvironmentSnapshot snap = map(16);
        DynamicObstacle blocker = new ConstantVelocityObstacle(1,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(2.5, F, 2.279115264289226)),
                new Vector3(0, 0, -0.10722515102248233), 0, 40, 0.0);
        var prof = profile(snap);
        var s = new SippActionPlanner(checker(snap), prof, snap,
                new SippActionPlanner.Config(1500, 30, 1, 0.2))
                .plan(new Vector3(0.5, F, 0.5), new Vector3(2.5, F, 0.5), 0, List.of(blocker), 40);
        assertTrue(s.success(), s.reason());
        assertTrue(s.timedPath().hasWait(), "this case requires a real WAIT step");
        assertExecutableSchedule(s.timedPath(), s.arrivalTick(), "moving blocker");
        Action wait = s.timedPath().steps().stream().filter(TimedPath.Step::waitStep)
                .findFirst().orElseThrow().action();
        assertEquals(wait.start(), wait.end(), "WAIT must not move");
    }
}
