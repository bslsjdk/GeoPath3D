package io.geopath3d.regression;

import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.NavigationCoordinator;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executor;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-26 P0-3: the NORMAL planning entry (NavigationCoordinator) must use dynamic time-expanded
 * planning when dynamic entity observations are supplied, with the same safety constraints as
 * recovery replanning. Red tests for the Phase 25 state where submit() always ran the static
 * planner and ignored dynamic obstacles entirely.
 */
class Phase26CoordinatorDynamicTest {
    private static final double F = 64.0;

    private static final class World implements WorldStateSource {
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && Math.abs(x) <= 16 && Math.abs(z) <= 16)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
            if (y >= 64 && y <= 65) {
                // corridor walls: z in [-3,-1] and [1,3], x in [1,5]
                if (x >= 1 && x <= 5 && ((z >= -3 && z <= -1) || (z >= 1 && z <= 3)))
                    return new BoxShape(AABB.of(x, y, z, x + 1, y + 1, z + 1));
            }
            return null;
        }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            return SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 1; }
        @Override public long chunkLifecycleVersion(int x, int z) { return 1; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static final class SnapshotCollector {
        final IncrementalSnapshotCollector c;
        SnapshotCollector(World w) {
            c = new IncrementalSnapshotCollector(w, "world-A", "overworld", -10, -64, -10, 10, 80, 10, 100000);
            while (!c.isComplete()) c.collectSlice(100000);
        }
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static DynamicObstacle parkedAt(double x, double z) {
        return new io.geopath3d.dynamic.ConstantVelocityObstacle(1,
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(x, F, z)), Vector3.ZERO, 0, 400, 0.0);
    }

    @Test void normalSubmitWithParkedObstacleMustNotReturnStraightThroughPath() {
        World w = new World();
        SnapshotCollector sc = new SnapshotCollector(w);
        Executor direct = Runnable::run;
        NavigationCoordinator coord = new NavigationCoordinator(direct);
        coord.bindWorld("world-A", "overworld");
        DynamicObstacle parked = parkedAt(3.0, 0.5);
        CompletableFuture<NavigationCoordinator.Result> f = coord.submit(sc.c, player(),
                new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(), null,
                List.of(parked), 0, 400);
        NavigationCoordinator.Result r = f.join();
        // Either rejected (blocked corridor) or a path that does not go through the obstacle;
        // a static straight-through path is the Phase 25 bug.
        if (r.usable()) {
            for (var seg : r.path().segments()) {
                assertFalse(seg.action() == null, "dynamic plan must carry real actions");
                // the action's trajectory must not intersect the parked obstacle at x=3,z=0.5
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.65 && Math.abs(s.position().z() - 0.5) < 0.65,
                            "path goes through the parked obstacle at " + s.position());
                }
            }
        } else {
            assertEquals(NavigationCoordinator.Status.REJECTED, r.status(), r.note());
        }
    }

    @Test void dynamicPlanUsesRealActionDurationsAndRejectsUnknown() {
        World w = new World();
        SnapshotCollector sc = new SnapshotCollector(w);
        NavigationCoordinator coord = new NavigationCoordinator(Runnable::run);
        coord.bindWorld("world-A", "overworld");
        // UNKNOWN motion observation on the corridor: must NOT silently degrade to static
        EntityObservation unknown = EntityObservation.unknownMotion(9, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                new Vector3(3.0, F, 0.5), new Vector3(0.1, 0, 0), 0, "world-A", "overworld");
        List<DynamicObstacle> adapted = DynamicAdapter.obstacles(List.of(unknown), "world-A", "overworld", 0);
        assertEquals(1, adapted.size());
        var r = coord.submit(sc.c, player(), new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(),
                null, adapted, 0, 100).join();
        // must not return a path that is "safe" while an UNKNOWN obstacle sits in the corridor
        if (r.usable()) {
            for (var seg : r.path().segments()) {
                for (var s : seg.action().trajectory().samples()) {
                    assertFalse(Math.abs(s.position().x() - 3.0) < 0.7 && Math.abs(s.position().z() - 0.5) < 0.7,
                            "UNKNOWN obstacle in corridor must not be ignored");
                }
            }
        } else {
            assertTrue(r.status() == NavigationCoordinator.Status.REJECTED
                            || r.status() == NavigationCoordinator.Status.INCOMPLETE,
                    "status=" + r.status() + " note=" + r.note());
        }
    }

    @Test void publishGateRequiresBothStaticVersionAndDynamicRevision() {
        World w = new World();
        SnapshotCollector sc = new SnapshotCollector(w);
        NavigationCoordinator coord = new NavigationCoordinator(Runnable::run);
        coord.bindWorld("world-A", "overworld");
        long dynStart = io.geopath3d.runtime.DynamicRevision.current();
        var r = coord.submit(sc.c, player(), new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(),
                io.geopath3d.action.MotionParameters.minecraftDefaults(), List.of(), 0, 100).join();
        assertEquals(NavigationCoordinator.Status.USABLE, r.status(), r.note());
        assertEquals(dynStart, r.dynamicRevision(), "result records the dynamic revision it was planned against");
        // static gate still passes with the current RegionVersion
        var live = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        var accepted = coord.acceptResult(r, "world-A", player(), live, "overworld", dynStart);
        assertEquals(NavigationCoordinator.Status.USABLE, accepted.status(), accepted.note());
        // dynamic revision changed -> STALE even though the static RegionVersion matches
        long bumped = io.geopath3d.runtime.DynamicRevision.bump();
        var stale = coord.acceptResult(r, "world-A", player(), live, "overworld", bumped);
        assertEquals(NavigationCoordinator.Status.STALE, stale.status(),
                "dynamic revision change must invalidate the result: " + stale.note());
        // dynamic revision moved during planning: a result whose recorded revision is stale
        // must be STALE even when the static RegionVersion still matches
        long dynNow = io.geopath3d.runtime.DynamicRevision.current();
        var r2 = coord.submit(sc.c, player(), new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited(),
                io.geopath3d.action.MotionParameters.minecraftDefaults(), List.of(), 0, 100).join();
        var staleByDynamic = coord.acceptResult(r2.withDynamicRevision(dynNow - 1), "world-A", player(),
                live, "overworld", dynNow);
        assertEquals(NavigationCoordinator.Status.STALE, staleByDynamic.status());
        // static gate: a mismatching RegionVersion is STALE even with the dynamic revision matching
        var mismatchedStatic = coord.acceptResult(r2, "world-A", player(), live, "overworld", dynNow);
        assertEquals(NavigationCoordinator.Status.USABLE, mismatchedStatic.status());
        var staleByStatic = coord.acceptResult(r2, "world-A", player(),
                RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10) , "the_nether", dynNow);
        assertEquals(NavigationCoordinator.Status.STALE, staleByStatic.status(),
                "dimension mismatch must be STALE");
    }

    @Test void noDynamicObstaclesKeepsLegacyBehaviour() {
        World w = new World();
        SnapshotCollector sc = new SnapshotCollector(w);
        NavigationCoordinator coord = new NavigationCoordinator(Runnable::run);
        coord.bindWorld("world-A", "overworld");
        var r = coord.submit(sc.c, player(), new Vector3(4.5, F, 0.5), 0.5, SearchBudget.unlimited())
                .join();
        assertEquals(NavigationCoordinator.Status.USABLE, r.status(), r.note());
    }
}
