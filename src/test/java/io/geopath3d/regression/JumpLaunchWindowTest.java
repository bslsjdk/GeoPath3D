package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.ChunkKey;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Jump input applied by an IPC bridge can lag a few ticks behind the controller tick that
 * emitted it. The launch window is configurable so a bounded IPC jitter does not abort a valid
 * jump; a jump that never launches must still fail safely.
 */
class JumpLaunchWindowTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class FakeWorld implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        void put(int x, int y, int z, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            blocks.put(k(x, y, z), new io.geopath3d.geometry.BoxShape(
                    io.geopath3d.geometry.AABB.of(minX, minY, minZ, maxX, maxY, maxZ)));
        }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 1; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static NavigationExecutionController.ExecutionHandle handle(FakeWorld w, Path p) {
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", -32, -32, 31, 31);
        ChunkCoverage cov = new ChunkCoverage(-32, 31, -32, 31, 0, 100,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(0, -1), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, -1), WorldStateSource.ChunkState.LOADED));
        return new NavigationExecutionController.ExecutionHandle(1, p, "world-A", "overworld", v, cov);
    }

    private static PlayerState state(double x, double y, double z, boolean onGround) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, onGround, false, false, false, false, false);
    }

    private static NavigationExecutionController.Input input(FakeWorld w, PlayerState p, double vx, double vy, double vz) {
        return new NavigationExecutionController.Input(p, "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", -32, -32, 31, 31),
                false, true, true, false, System.nanoTime(), null, true, null, vx, vy, vz);
    }

    private record Run(NavigationExecutionController.State state, String note,
                       NavigationExecutionController.Output last) {}

    /** Drives the jump action while the jump input takes effect {@code delayTicks} later. */
    private static Run runJump(int delayTicks, Integer windowTicks) {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        CollisionWorld cw = env.world();
        FakeWorld fw = new FakeWorld();
        for (var o : env.objects) {
            var b = o.worldBounds();
            for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                    fw.put(x, (int) Math.floor(b.minY()), z, b.minX(), b.minY(), b.minZ(), b.maxX(), b.maxY(), b.maxZ());
        }
        Action jump = new ActionGenerator(PROFILE, cw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        assertNotNull(jump);
        assertEquals(ActionKind.JUMP, jump.kind());
        List<PathSegment> segs = new ArrayList<>();
        segs.add(PathSegment.ofAction(jump));
        Path path = Path.ofWithSegments(List.of(jump.start(), jump.end()), segs, PROFILE, 1);
        ValidationResult vr = new PathValidator(cw).validate(path);
        assertTrue(vr.valid(), "test path must validate: " + vr.failures());
        path = path.withValidation(vr);

        NavigationExecutionController c = new NavigationExecutionController();
        if (windowTicks != null) c.setJumpLaunchWindowTicks(windowTicks);
        c.start(handle(fw, path));

        double px = jump.start().x(), py = jump.start().y(), pz = jump.start().z();
        boolean onGround = true;
        double vx = 0, vy = 0, vz = 0;
        int tickInAction = 0;
        boolean jumpSeen = false;
        int delayLeft = -1;
        NavigationExecutionController.Output out = null;
        for (int t = 0; t < 200; t++) {
            out = c.tick(input(fw, state(px, py, pz, onGround), vx, vy, vz));
            if (out.jump() && !jumpSeen) {
                jumpSeen = true;
                delayLeft = delayTicks;
            }
            if (c.state() == NavigationExecutionController.State.ARRIVED) break;
            if (out.releaseInput()) break;
            if (delayLeft > 0) {
                delayLeft--;
                continue; // input not applied yet: player stays at the start
            }
            ActionTrajectory.Sample next = jump.trajectory().samples()
                    .get(Math.min(tickInAction + 1, jump.ticks()));
            vx = next.velocity().x(); vy = next.velocity().y(); vz = next.velocity().z();
            px = next.position().x(); py = next.position().y(); pz = next.position().z();
            onGround = next.onGround();
            tickInAction++;
        }
        return new Run(c.state(), c.note(), out);
    }

    @Test
    void defaultWindowFailsWhenJumpIsDelayedFourTicks() {
        Run run = runJump(4, null);
        assertNotNull(run.last());
        assertEquals(NavigationExecutionController.State.FAILED, run.state(), run.note());
        assertTrue(run.last().releaseInput(), "failed jump must release input");
        assertTrue(run.note().contains("jump did not launch"), run.note());
    }

    @Test
    void raisedWindowToleratesBoundedBridgeJitterAndArrives() {
        Run run = runJump(4, 6);
        assertNotNull(run.last());
        assertEquals(NavigationExecutionController.State.ARRIVED, run.state(), run.note());
    }

    @Test
    void jumpThatNeverLaunchesStillFailsWithRaisedWindow() {
        Run run = runJump(50, 6);
        assertEquals(NavigationExecutionController.State.FAILED, run.state(), run.note());
        assertTrue(run.last().releaseInput());
        assertTrue(run.note().contains("jump did not launch"), run.note());
    }
}
