package io.geopath3d.api;

import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PathVersionGate;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Reference mapping of the mc-ai incremental-event protocol to WorldStateSource change
 * tracking: BlockChange affected regions, ChangeRange completeness, RegionVersion gates and
 * NavigationExecutionController stale/continue behaviour. Pure Java, synthetic world.
 */
class ChangeGateIntegrationTest {
    private static final double FLOOR_TOP = 64.0;
    private static final String WORLD = "world-1";
    private static final String DIM = "overworld";

    /** WorldStateSource with a bounded change history, like the mc-ai adapter will implement. */
    private static final class TrackedWorld implements WorldStateSource {
        long env = 1;
        boolean reliable = true;
        boolean truncated = false;
        String worldToken = WORLD;
        final Map<Long, Long> chunkVersions = new HashMap<>();
        final Map<Long, Long> chunkLifecycles = new HashMap<>();
        final Map<Long, ChunkState> states = new HashMap<>();
        final List<BlockChange> changes = new ArrayList<>();
        long lastVersion = 1;

        private static long key(int cx, int cz) { return ((long) cx << 32) ^ (cz & 0xffffffffL); }

        @Override public ChunkState chunkState(int blockX, int blockZ) {
            return states.getOrDefault(key(blockX >> 4, blockZ >> 4), ChunkState.LOADED);
        }

        @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) {
            if (blockY == 63 && blockX >= -8 && blockX <= 8 && blockZ >= -8 && blockZ <= 8)
                return new BoxShape(AABB.of(blockX, 63, blockZ, blockX + 1, 64, blockZ + 1));
            return null;
        }

        @Override public SurfaceProperties surfacePropertiesAt(int blockX, int blockY, int blockZ) {
            return SurfaceProperties.defaultSurface();
        }

        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int blockX, int blockZ) {
            return chunkVersions.getOrDefault(key(blockX >> 4, blockZ >> 4), 1L);
        }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public long chunkLifecycleVersion(int blockX, int blockZ) {
            return chunkLifecycles.getOrDefault(key(blockX >> 4, blockZ >> 4), 1L);
        }
        @Override public Object worldIdentity() { return worldToken; }
        @Override public String worldDimension() { return DIM; }
        @Override public int minY() { return 60; }
        @Override public int maxY() { return 80; }
        @Override public boolean supportsChangeTracking() { return true; }
        @Override public List<BlockChange> changesSince(long sinceEnvironmentVersion) {
            if (truncated) return null;
            List<BlockChange> out = new ArrayList<>();
            for (BlockChange c : changes) if (c.version() > sinceEnvironmentVersion) out.add(c);
            return out;
        }

        void bumpChunk(int cx, int cz) {
            long k = key(cx, cz);
            chunkVersions.put(k, chunkVersions.getOrDefault(k, 1L) + 1);
        }

        void blockChange(int x, int y, int z, int radiusXZ, int radiusY, String kind) {
            env++;
            lastVersion = env;
            bumpChunk(x >> 4, z >> 4);
            changes.add(new BlockChange(x, y, z,
                    x - radiusXZ, y - radiusY, z - radiusXZ,
                    x + radiusXZ, y + radiusY, z + radiusXZ, env, kind));
        }

        void chunkLifecycleChange(int cx, int cz, int minY, int maxY, String kind) {
            env++;
            lastVersion = env;
            long k = key(cx, cz);
            chunkLifecycles.put(k, chunkLifecycles.getOrDefault(k, 1L) + 1);
            chunkVersions.put(k, chunkVersions.getOrDefault(k, 1L) + 1);
            changes.add(new BlockChange(cx * 16, minY, cz * 16,
                    cx * 16, minY, cz * 16, cx * 16 + 15, maxY, cz * 16 + 15, env, kind));
        }
    }

    private static PlayerState player() {
        return PlayerState.ofMinecraftFeet(0.5, FLOOR_TOP, 0.5, 0.6, 1.8, true, false, false, false, false, false);
    }

    private static final class Chain {
        final TrackedWorld source = new TrackedWorld();
        final GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        final Path path;
        final PlanOutput plan;
        final RegionVersion before;
        final Set<io.geopath3d.runtime.ChunkKey> pathChunks;

        Chain() {
            IncrementalSnapshotCollector collector = new IncrementalSnapshotCollector(source, WORLD, DIM,
                    -4, 63, -4, 4, 65, 4, 64);
            int guard = 0;
            while (!collector.isComplete() && guard++ < 1000) collector.collectSlice(64);
            assertTrue(collector.isComplete());
            var built = collector.build();
            EnvironmentSnapshot snapshot = built.snapshot();
            PlayerState p = player();
            MovementProfile profile = MinecraftPlayerProfiles.fromState(p);
            GoalContext ctx = new GoalContext(snapshot, p, 0f, 100L, Map.of(), profile, 4.5, 1.62);
            GoalSpec goal = new GoalSpec.WorldPosition(new Vector3(2.5, FLOOR_TOP, 0.5));
            PlannerRequest request = api.request().start(p.feet()).goal(new Vector3(2.5, FLOOR_TOP, 0.5))
                    .profile(profile).environment(snapshot)
                    .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snapshot.worldBounds()))
                    .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build();
            plan = api.planOutput(request, goal, ctx, 1L, collector.completedVersion(), null, 1000L);
            assertEquals(PlanStatus.SUCCESS, plan.status(), "diagnostics=" + plan.diagnostics());
            path = plan.path();
            before = collector.completedVersion();
            pathChunks = RegionVersion.pathChunkKeys(path.waypoints(), 0.9);
        }

        RegionVersion live() {
            return RegionVersion.captureForChunks(source, WORLD, DIM, pathChunks);
        }

        PathVersionGate.Decision gate(RegionVersion after) {
            WorldStateSource.ChangeRange range = source.changesBetween(before.environmentVersion());
            return PathVersionGate.evaluate(before, after, range.changes(), range.complete(),
                    path.waypoints(), 0.9, 2.5);
        }
    }

    @Test
    void farChangeInSameChunkIsIgnoredButCorridorAndLifecycleChangesStale() {
        Chain c = new Chain();
        RegionVersion base = c.before;

        // unrelated block change far from the path corridor, inside the same chunk
        c.source.blockChange(6, 64, 6, 1, 1, "block_update");
        RegionVersion live1 = c.live();
        assertFalse(base.matches(live1), "path chunk version must change");
        var d1 = c.gate(live1);
        assertFalse(d1.stale(), "far change must not stale: " + d1.reason());

        // change directly in the path corridor (block + 3x3x3 affected region)
        Chain c2 = new Chain();
        c2.source.blockChange(1, 64, 0, 1, 1, "block_update");
        var d2 = c2.gate(c2.live());
        assertTrue(d2.stale(), "corridor change must stale");
        assertTrue(d2.reason().contains("corridor"), d2.reason());

        // chunk refresh covers the whole column and must stale
        Chain c3 = new Chain();
        c3.source.chunkLifecycleChange(0, 0, 60, 80, "chunk_refresh");
        var d3 = c3.gate(c3.live());
        assertTrue(d3.stale(), "chunk lifecycle change must stale");
    }

    @Test
    void versionBumpWithoutRecordsOrIncompleteHistoryOrUnreliableSourceIsConservativeStale() {
        // chunk version bumped but no change record explains it
        Chain c1 = new Chain();
        c1.source.env++;
        c1.source.bumpChunk(0, 0);
        var d1 = c1.gate(c1.live());
        assertTrue(d1.stale(), "version bump without records must stale");
        assertTrue(d1.reason().contains("no change records"), d1.reason());

        // change tracking history truncated -> incomplete range
        Chain c2 = new Chain();
        c2.source.blockChange(6, 64, 6, 1, 1, "block_update");
        c2.source.truncated = true;
        WorldStateSource.ChangeRange range = c2.source.changesBetween(c2.before.environmentVersion());
        assertFalse(range.complete(), "truncated history must be incomplete");
        var d2 = PathVersionGate.evaluate(c2.before, c2.live(), range.changes(), range.complete(),
                c2.path.waypoints(), 0.9, 2.5);
        assertTrue(d2.stale(), "incomplete history must stale");
        assertTrue(d2.reason().contains("no complete change records"), d2.reason());

        // unreliable chunk versions
        Chain c3 = new Chain();
        c3.source.reliable = false;
        c3.source.blockChange(6, 64, 6, 1, 1, "block_update");
        var d3 = c3.gate(c3.live());
        assertTrue(d3.stale(), "unreliable versions must stale");
        assertTrue(d3.reason().contains("unreliable"), d3.reason());
    }

    @Test
    void worldSwitchAndChunkStateChangeAlwaysStale() {
        Chain c1 = new Chain();
        TrackedWorld other = new TrackedWorld();
        other.worldToken = "world-2";
        RegionVersion switched = RegionVersion.captureForChunks(other, "world-2", DIM, c1.pathChunks);
        var d1 = PathVersionGate.evaluate(c1.before, switched, List.of(), true, c1.path.waypoints(), 0.9, 2.5);
        assertTrue(d1.stale(), "world switch must stale");
        assertTrue(d1.reason().contains("world changed"), d1.reason());

        Chain c2 = new Chain();
        c2.source.states.put(TrackedWorld.key(0, 0), WorldStateSource.ChunkState.UNLOADED);
        var d2 = PathVersionGate.evaluate(c2.before, c2.live(), List.of(), true, c2.path.waypoints(), 0.9, 2.5);
        assertTrue(d2.stale(), "chunk state change must stale");
        assertTrue(d2.reason().contains("state changed"), d2.reason());
    }

    @Test
    void controllerContinuesOnUnrelatedChangeAndStalesOnCorridorOrIncompleteRange() {
        Chain c = new Chain();
        NavigationExecutionController controller = new NavigationExecutionController();
        controller.start(new NavigationExecutionController.ExecutionHandle(1L, c.path, WORLD, DIM,
                c.before, c.plan.regionVersion() == null ? null : coverageFor(c)));
        PlayerState p = player();
        // tick 1: no change
        var o1 = controller.tick(new NavigationExecutionController.Input(p, WORLD, DIM, c.live(),
                false, true, true, false, 1_000_000L, List.of(), true,
                c.source.changesBetween(c.before.environmentVersion()), 0, 0, 0));
        assertEquals(NavigationExecutionController.State.RUNNING, o1.state(), "note=" + o1.note());

        // tick 2: unrelated change far from corridor -> continues and adopts new baseline
        c.source.blockChange(6, 64, 6, 1, 1, "block_update");
        var range2 = c.source.changesBetween(c.before.environmentVersion());
        var o2 = controller.tick(new NavigationExecutionController.Input(p, WORLD, DIM, c.live(),
                false, true, true, false, 2_000_000L, range2.changes(), range2.complete(), range2, 0, 0, 0));
        assertEquals(NavigationExecutionController.State.RUNNING, o2.state(), "note=" + o2.note());

        // tick 3: corridor change -> STALE and release input
        c.source.blockChange(1, 64, 0, 1, 1, "block_update");
        var range3 = c.source.changesBetween(c.before.environmentVersion() + 1);
        var o3 = controller.tick(new NavigationExecutionController.Input(p, WORLD, DIM, c.live(),
                false, true, true, false, 3_000_000L, range3.changes(), range3.complete(), range3, 0, 0, 0));
        assertEquals(NavigationExecutionController.State.STALE, o3.state(), "note=" + o3.note());
        assertTrue(o3.releaseInput(), "stale must release input");
        assertTrue(o3.note().contains("corridor"), o3.note());

        // fresh controller with an incomplete range -> STALE
        Chain c2 = new Chain();
        NavigationExecutionController controller2 = new NavigationExecutionController();
        controller2.start(new NavigationExecutionController.ExecutionHandle(2L, c2.path, WORLD, DIM,
                c2.before, coverageFor(c2)));
        c2.source.blockChange(6, 64, 6, 1, 1, "block_update");
        c2.source.truncated = true;
        var range = c2.source.changesBetween(c2.before.environmentVersion());
        var o4 = controller2.tick(new NavigationExecutionController.Input(player(), WORLD, DIM, c2.live(),
                false, true, true, false, 4_000_000L, range.changes(), range.complete(), range, 0, 0, 0));
        assertEquals(NavigationExecutionController.State.STALE, o4.state(), "note=" + o4.note());
        assertTrue(o4.note().contains("does not cover") || o4.note().contains("incomplete"), o4.note());
    }

    private static io.geopath3d.runtime.ChunkCoverage coverageFor(Chain c) {
        return new io.geopath3d.runtime.ChunkCoverage(-4, 4, -4, 4, 63, 65,
                Map.of(new io.geopath3d.runtime.ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED));
    }
}
