package io.geopath3d.api;

import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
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
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Reference integration chain on a synthetic world: WorldStateSource -> incremental snapshot
 * collection -> goal resolution -> PlanOutput gate -> NavigationExecutionController tick.
 * This is the pure-Java contract chain mc-ai implements against; no game classes are involved.
 */
class IntegrationChainTest {
    private static final double FLOOR_TOP = 64.0;

    private static final class FlatWorld implements WorldStateSource {
        long env = 5;

        @Override public ChunkState chunkState(int blockX, int blockZ) { return ChunkState.LOADED; }

        @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) {
            if (blockY == 63 && blockX >= -8 && blockX <= 8 && blockZ >= -8 && blockZ <= 8)
                return new BoxShape(AABB.of(blockX, 63, blockZ, blockX + 1, 64, blockZ + 1));
            return null;
        }

        @Override public SurfaceProperties surfacePropertiesAt(int blockX, int blockY, int blockZ) {
            return SurfaceProperties.defaultSurface();
        }

        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int blockX, int blockZ) { return 1L; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public long chunkLifecycleVersion(int blockX, int blockZ) { return 0L; }
        @Override public Object worldIdentity() { return "world-1"; }
        @Override public String worldDimension() { return "overworld"; }
        @Override public int minY() { return 60; }
        @Override public int maxY() { return 80; }
    }

    private static PlayerState player(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    @Test
    void collectorToGoalResolutionToPlanOutputToExecutionController() {
        FlatWorld source = new FlatWorld();
        IncrementalSnapshotCollector collector = new IncrementalSnapshotCollector(source, "world-1",
                "overworld", -4, 63, -4, 4, 65, 4, 64);
        int slices = 0;
        while (!collector.isComplete() && slices < 1000) {
            collector.collectSlice(64);
            slices++;
        }
        assertTrue(collector.isComplete(), "collection should complete");
        assertTrue(collector.isConsistent(), "inconsistency=" + collector.inconsistency());
        assertTrue(slices > 1, "collection must be sliced, slices=" + slices);
        IncrementalSnapshotCollector.SnapshotResult built = collector.build();
        EnvironmentSnapshot snapshot = built.snapshot();
        ChunkCoverage coverage = built.coverage();
        RegionVersion version = collector.completedVersion();
        assertNotNull(version);
        assertTrue(version.reliable());
        assertEquals(5L, version.environmentVersion());

        PlayerState player = player(0.5, FLOOR_TOP, 0.5);
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player);
        GoalContext ctx = new GoalContext(snapshot, player, 0f, 100L, Map.of(), profile, 4.5, 1.62);
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);

        GoalSpec goal = new GoalSpec.WorldPosition(new Vector3(2.5, FLOOR_TOP, 0.5));
        GoalResolution resolution = api.resolveGoal(goal, ctx);
        assertEquals(GoalResolution.Status.RESOLVED, resolution.status());
        assertEquals(goalPosition(), resolution.best().feetPosition());

        PlannerRequest request = api.request().start(player.feet()).goal(goalPosition())
                .profile(profile).environment(snapshot)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snapshot.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).budget(SearchBudget.unlimited()).build();
        PlanOutput out = api.planOutput(request, goal, ctx, 7L, version, null, 1234L);
        assertEquals(PlanStatus.SUCCESS, out.status(), "diagnostics=" + out.diagnostics());
        assertTrue(out.executable());
        assertEquals(7L, out.requestId());
        assertEquals(version, out.regionVersion());
        assertEquals(snapshot.revision(), out.environmentVersion());
        assertEquals(1234L, out.validUntilTick());
        assertEquals(goalPosition(), out.resolvedGoal().feetPosition());
        assertEquals(goalPosition(), out.expectedMotionState().position());
        assertTrue(out.path().validationStatus() == Path.ValidationStatus.VALID);
        assertFalse(out.preconditions().isEmpty());

        NavigationExecutionController controller = new NavigationExecutionController();
        NavigationExecutionController.ExecutionHandle handle = new NavigationExecutionController.ExecutionHandle(
                7L, out.path(), "world-1", "overworld", version, coverage);
        controller.start(handle);
        assertTrue(controller.state() == NavigationExecutionController.State.READY);
        NavigationExecutionController.Output tick = controller.tick(new NavigationExecutionController.Input(
                player, "world-1", "overworld", version, false, true,
                coverage.covers(player.box()), false, 1_000_000L));
        assertEquals(NavigationExecutionController.State.RUNNING, tick.state(), "note=" + tick.note());
        assertTrue(tick.forward() > 0.0, "forward=" + tick.forward());
        assertTrue(Float.isFinite(tick.yawDegrees()), "yaw=" + tick.yawDegrees());
        assertEquals(goalPosition(), tick.waypoint());
        assertFalse(tick.releaseInput());
        controller.stop();
        assertEquals(NavigationExecutionController.State.STOPPED, controller.state());
    }

    private static Vector3 goalPosition() { return new Vector3(2.5, FLOOR_TOP, 0.5); }
}
