package io.geopath3d.regression;

import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.*;
import org.junit.jupiter.api.Test;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-37: correctness of the measured performance caches (no behavior/safety change). */
class Phase37OptimizationTest {
    static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        long env = 1, chunkVersion = 1;
        World() {
            for (int x = -8; x <= 8; x++) for (int z = -8; z <= 8; z++) {
                blocks.put(k(x, 63, z), new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
            }
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(k(x, y, z));
            return sp != null ? sp : SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    @Test void collectorBuildCacheIsImmutableAndCancelledCollectorRefusesBuild() {
        World w = new World();
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(w, "world-A", "overworld",
                -4, 60, -4, 4, 68, 4, 100000);
        while (!c.collectSlice(100000)) { }
        var a = c.build();
        var b = c.build();
        assertSame(a, b, "completed snapshot build must be reused, not rebuilt");
        assertSame(a.snapshot(), b.snapshot());
        c.cancel();
        assertThrows(IllegalStateException.class, c::build, "cancelled collector must never publish a snapshot");
    }

    @Test void entityTrackerRetainOnlyKeepsBoundedHistory() {
        EntityMotionTracker t = new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
        for (int tick = 0; tick < 20; tick++)
            for (long e = 0; e < 8; e++)
                t.record(e, tick, new Vector3(0.5 + e, 64, 0.5), new Vector3(0, 0, 0));
        assertEquals(8, t.trackedEntities());
        assertTrue(t.totalHistorySamples() <= 8 * 3, "history is bounded by minHistory per entity");
        t.retainOnly(Set.of(1L, 2L, 3L));
        assertEquals(3, t.trackedEntities());
        assertTrue(t.totalHistorySamples() <= 3 * 3);
        t.retainOnly(Set.of());
        assertEquals(0, t.trackedEntities());
    }

    @Test void entityObservationPredictionIsCachedAndExpiredStillRefuses() {
        World w = new World();
        var shape = new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3));
        EntityObservation o = EntityObservation.unknownMotion(7L, "zombie", shape,
                new Vector3(1.5, 64, 1.5), new Vector3(0.1, 0, 0), 100, "world-A", "overworld");
        EntityPrediction p1 = o.predict(100);
        EntityPrediction p2 = o.predict(105);
        assertSame(p1, p2, "immutable prediction must be reused across ticks");
        assertThrows(IllegalStateException.class, () -> o.predict(200), "expired observation must refuse");
    }

    @Test void runningDynamicMonitorReusesSuffixBoundsWithoutChangingVerdicts() throws Exception {
        World w = new World();
        var env = new io.geopath3d.environment.EnvironmentSnapshot(1,
                List.of(new io.geopath3d.environment.CollisionObject(1, new BoxShape(AABB.of(-8, 63, -8, 8, 64, 8)), Transform3D.IDENTITY)),
                AABB.of(-8, 60, -8, 8, 70, 8));
        var cw = new CollisionWorld(env);
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, 64, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                io.geopath3d.action.MotionParameters.minecraftDefaults(), null, false);
        var action = new io.geopath3d.action.ActionGenerator(profile, cw)
                .generate(new Vector3(0.5, 64, 0.5), new Vector3(1.5, 64, 0.5), false).action();
        assertNotNull(action);
        List<DynamicObstacle> obstacles = List.of(new ConstantVelocityObstacle(-9001L,
                new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(1.5, 64, 1.5)), new Vector3(0, 0, -0.05), 0, 5000, 0.05));
        RunningDynamicMonitor m = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
        var v1 = m.check(action, 2, 100, 160, profile, obstacles);
        var v2 = m.check(action, 2, 101, 161, profile, obstacles);
        assertEquals(v1.risk(), v2.risk(), "cached broad phase must not change the verdict");
        java.lang.reflect.Field f = RunningDynamicMonitor.class.getDeclaredField("cachedSuffixBounds");
        f.setAccessible(true);
        AABB[] cached = (AABB[]) f.get(m);
        assertNotNull(cached);
        assertEquals(action.trajectory().samples().size(), cached.length,
                "monitor cache is bounded by one action's sample count");
    }
}
