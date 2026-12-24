package io.geopath3d.regression;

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
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P2-8: SIPP (safe-interval path planning) over action macros, differentially checked
 * against the time-expanded Dijkstra reference within a finite prediction window.
 * A SIPP state is (rest position, safe interval, arrival tick). For every action edge the
 * feasible departure interval is computed from the full action-time collision profile; the
 * arrival tick and the target's safe interval must be consistent. If SIPP disagrees with the
 * reference on any generated case, it must NOT replace the reference implementation.
 */
class Phase26SippTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot map(long seed) {
        Random rnd = new Random(seed);
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Map<Long, SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -8; x <= 8; x++)
            for (int z = -8; z <= 8; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        long id = 50000;
        int walls = 2 + rnd.nextInt(3);
        for (int i = 0; i < walls; i++) {
            int x = 2 + rnd.nextInt(4);
            int z = -2 + rnd.nextInt(5);
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 64, z, x + 1, 65, z + 1)),
                    Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, 63, -8, 9, 80, 9), new SurfacePropertyMap(surf));
    }

    private static List<DynamicObstacle> obstacles(long seed, int n, long window) {
        Random rnd = new Random(seed * 31 + 7);
        List<DynamicObstacle> out = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            double x = 2 + rnd.nextInt(4);
            double z = 3 + rnd.nextDouble() * 3;
            double vz = -(0.08 + rnd.nextDouble() * 0.12);
            out.add(new ConstantVelocityObstacle(700000L + i,
                    new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                    Transform3D.translation(new Vector3(x, F, z)), new Vector3(0, 0, vz), 0, window, 0.0));
        }
        return out;
    }

    private static TemporalActionPlanner planner(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        return new TemporalActionPlanner(checker, profile, snap,
                new TemporalActionPlanner.Config(mode, maxExp, 40, 5, 0.2, true));
    }

    private static SippActionPlanner sipp(EnvironmentSnapshot snap, int maxExp) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        return new SippActionPlanner(checker, profile, snap, new SippActionPlanner.Config(maxExp, 40, 5, 0.2));
    }

    @Test void sippMatchesDijkstraOnGeneratedCases() {
        int compared = 0, solvable = 0;
        for (long seed = 1; seed <= 4; seed++) {
            EnvironmentSnapshot snap = map(seed);
            List<DynamicObstacle> obs = obstacles(seed, 1 + (int) (seed % 2), 180);
            var ref = planner(snap, TemporalActionPlanner.Mode.DIJKSTRA, 15000)
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, obs, 180);
            var s = sipp(snap, 15000).plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, obs, 180);
            compared++;
            if (ref.success() && s.success()) {
                assertEquals(ref.arrivalTick(), s.arrivalTick(),
                        "seed " + seed + ": SIPP arrival " + s.arrivalTick() + " != Dijkstra " + ref.arrivalTick());
                solvable++;
            } else {
                assertEquals(ref.success(), s.success(),
                        "seed " + seed + ": SIPP success " + s.success() + " != reference " + ref.success()
                                + " (sipp=" + s.reason() + ", ref=" + ref.reason() + ")");
            }
        }
        assertTrue(compared >= 4 && solvable >= 2, "compared=" + compared + " solvable=" + solvable);
    }

    @Test void sippRefusesUnprovableObstacles() {
        EnvironmentSnapshot snap = map(9);
        DynamicObstacle unknown = new DynamicObstacle() {
            public long id() { return 1; }
            public io.geopath3d.geometry.Shape3D shape() { return new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)); }
            public Transform3D transformAt(double t) { return Transform3D.translation(new Vector3(3.0, F, 0.5)); }
            public AABB boundsOver(double a, double b) { return AABB.of(2.65, F, 0.15, 3.35, F + 1.8, 0.85); }
            public double validFrom() { return 0; }
            public double validTo() { return 180; }
            public double errorAt(double t) { return Double.NaN; }
            public io.geopath3d.dynamic.MotionSegment motionOver(double a, double b) {
                return io.geopath3d.dynamic.MotionSegment.unknown();
            }
            public double maxErrorOver(double a, double b) { return Double.NaN; }
        };
        var r = sipp(snap, 15000).plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(unknown), 180);
        if (r.success()) {
            for (var seg : r.path().segments()) {
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.65 && Math.abs(s.position().z() - 0.5) < 0.65,
                            "SIPP must not enter an UNKNOWN obstacle volume");
                }
            }
        }
    }
}
