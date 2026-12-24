package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.SnapshotMotionQuery;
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
import io.geopath3d.path.Path;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-27 P0-1.2: WAIT execution contract in the executor.
 *
 * When the current action is a WAIT macro the executor must:
 *  - issue zero controls (forward=0, sideways=0, jump=false) every tick;
 *  - require a real grounded rest state (no air WAIT, no position teleport);
 *  - fail if ground support is lost or the player drifts while waiting;
 *  - require the full wait duration before continuing to the next action.
 */
class Phase27WaitExecutionTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    private static final class World implements WorldStateSource {
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && Math.abs(x) <= 16 && Math.abs(z) <= 16)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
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

    private static io.geopath3d.runtime.ChunkCoverage coverage() {
        java.util.Map<io.geopath3d.runtime.ChunkKey, WorldStateSource.ChunkState> states = new java.util.LinkedHashMap<>();
        for (int cx = -1; cx <= 1; cx++)
            for (int cz = -1; cz <= 1; cz++)
                states.put(io.geopath3d.runtime.ChunkKey.ofBlock(cx * 16, cz * 16), WorldStateSource.ChunkState.LOADED);
        return new io.geopath3d.runtime.ChunkCoverage(-16, 31, -16, 31, -64, 80, states);
    }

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

    private static NavigationExecutionController.Input input(EnvironmentSnapshot snap, double x, double y,
                                                              double z, double vx, double vy, double vz,
                                                              boolean onGround, boolean supported) {
        var ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, onGround, false, false, false, false, false);
        World w = new World();
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        return new NavigationExecutionController.Input(ps, "world-A", "overworld", v,
                false, supported, true, false, 0, null, true, null, vx, vy, vz);
    }

    private static Path waitThenWalk(EnvironmentSnapshot snap) {
        var prof = profile(snap);
        var world = new CollisionWorld(snap);
        Action wait = io.geopath3d.action.WaitAction.build(prof, world, new Vector3(0.5, F, 0.5), 8);
        assertNotNull(wait, "WAIT action must build on supported ground");
        Action walk = new io.geopath3d.action.ActionGenerator(prof, world)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(2.5, F, 0.5), false).action();
        assertNotNull(walk);
        var segs = List.of(io.geopath3d.path.PathSegment.ofAction(wait),
                io.geopath3d.path.PathSegment.ofAction(walk));
        Path p = Path.fromSegments(segs, prof, snap.revision());
        return p.withValidation(io.geopath3d.validation.ValidationResult.ok(2));
    }

    @Test void waitExecutesZeroControlsAndStaysInPlace() {
        EnvironmentSnapshot snap = floor();
        Path path = waitThenWalk(snap);
        World w = new World();
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        var ctl = new NavigationExecutionController();
        ctl.start(new NavigationExecutionController.ExecutionHandle(1, path, "world-A", "overworld",
                v, coverage()));
        // tick through the WAIT: every output must be zero input, jump=false, still in place
        int waitTicks = 0;
        for (int i = 0; i < 20; i++) {
            var out = ctl.tick(input(snap, 0.5, F, 0.5, 0, -0.0784000015258789, 0, true, true));
            assertNotNull(out);
            if (ctl.currentAction() == null) break;
            if (ctl.currentAction().kind() == ActionKind.WAIT) {
                waitTicks++;
                assertEquals(0.0, out.forward(), 0.0, "WAIT forward must be 0");
                assertEquals(0.0, out.sideways(), 0.0, "WAIT sideways must be 0");
                assertFalse(out.jump(), "WAIT must not jump");
                assertEquals(ActionKind.WAIT.name(), out.actionKind());
                assertTrue(out.forward() == 0 && out.sideways() == 0);
            } else break;
        }
        assertEquals(8, waitTicks, "WAIT must be executed for exactly its duration (8 ticks)");
    }

    @Test void waitRejectedWhenAirborne() {
        EnvironmentSnapshot snap = floor();
        Path path = waitThenWalk(snap);
        World w = new World();
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        var ctl = new NavigationExecutionController();
        ctl.start(new NavigationExecutionController.ExecutionHandle(1, path, "world-A", "overworld",
                v, coverage()));
        var out = ctl.tick(input(snap, 0.5, F + 1.0, 0.5, 0, 0.2, 0, false, true));
        assertEquals(NavigationExecutionController.State.FAILED, out.state(),
                "WAIT must not execute in the air: " + out.note());
    }

    @Test void waitFailsWhenSupportLostDuringWait() {
        EnvironmentSnapshot snap = floor();
        Path path = waitThenWalk(snap);
        World w = new World();
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        var ctl = new NavigationExecutionController();
        ctl.start(new NavigationExecutionController.ExecutionHandle(1, path, "world-A", "overworld",
                v, coverage()));
        var out1 = ctl.tick(input(snap, 0.5, F, 0.5, 0, -0.0784000015258789, 0, true, true));
        assertEquals(NavigationExecutionController.State.RUNNING, out1.state());
        // support disappears mid-wait
        var out2 = ctl.tick(input(snap, 0.5, F, 0.5, 0, -0.0784000015258789, 0, true, false));
        assertEquals(NavigationExecutionController.State.FAILED, out2.state(),
                "WAIT must fail when ground support is lost");
    }

    @Test void waitRejectsPositionTeleport() {
        EnvironmentSnapshot snap = floor();
        Path path = waitThenWalk(snap);
        World w = new World();
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -10, -10, 10, 10);
        var ctl = new NavigationExecutionController();
        ctl.start(new NavigationExecutionController.ExecutionHandle(1, path, "world-A", "overworld",
                v, coverage()));
        ctl.tick(input(snap, 0.5, F, 0.5, 0, -0.0784000015258789, 0, true, true));
        // player is moved away while the WAIT macro expects the original position
        var out = ctl.tick(input(snap, 2.5, F, 0.5, 0, -0.0784000015258789, 0, true, true));
        assertEquals(NavigationExecutionController.State.FAILED, out.state(),
                "WAIT must not silently follow a teleported player: " + out.note());
    }
}
