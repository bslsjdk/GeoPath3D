package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-34: the real-client acceptance deviation scenario pushed the player 1.6 blocks off the
 * path (between maxDeviation 1.0 and hardDeviation 2.0) and the action path ended FAILED
 * ("action trajectory deviation=1.6") instead of the state-machine contract PAUSED + released
 * input. The action-trajectory check failed every deviation > 0.9 after 12 ticks and never
 * consulted hardDeviation, contradicting the polyline contract.
 *
 * Fixed contract (same for polyline and action paths):
 *   deviation > hardDeviation (2.0)          -> FAILED, input released
 *   maxDeviation < deviation <= hardDeviation -> PAUSED for revalidation, input released
 */
class Phase34ActionDeviationPauseTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class FakeWorld implements WorldStateSource {
        final Map<Long, io.geopath3d.geometry.Shape3D> blocks = new java.util.concurrent.ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new java.util.concurrent.ConcurrentHashMap<>();
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        FakeWorld() { for (int cx = -2; cx <= 2; cx++) for (int cz = -2; cz <= 2; cz++) states.put(ck(cx, cz), ChunkState.LOADED); }
        void put(int x, int y, int z, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            blocks.put(k(x, y, z), new io.geopath3d.geometry.BoxShape(
                    io.geopath3d.geometry.AABB.of(minX, minY, minZ, maxX, maxY, maxZ)));
        }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.LOADED); }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 0; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static PlayerState state(double x, double y, double z, boolean onGround) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, onGround, false, false, false, false, false);
    }

    private static NavigationExecutionController.Input input(FakeWorld w, PlayerState p) {
        return new NavigationExecutionController.Input(p, "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", -32, -32, 31, 31),
                false, true, true, false, System.nanoTime(), null, true, null, 0, 0, 0);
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

    private static Path flatWalkPath(Action[] out) {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        CollisionWorld cw = env.world();
        ActionGenerator gen = new ActionGenerator(PROFILE, cw);
        Action walk = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(3.5, F, 0.5), false).action();
        assertNotNull(walk);
        assertEquals(ActionKind.WALK, walk.kind());
        out[0] = walk;
        List<PathSegment> segs = new ArrayList<>();
        segs.add(PathSegment.ofAction(walk));
        List<Vector3> pts = new ArrayList<>();
        pts.add(walk.start());
        pts.add(walk.end());
        Path p = Path.ofWithSegments(pts, segs, PROFILE, 1);
        var vr = new PathValidator(cw).validate(p);
        assertTrue(vr.valid(), "path must validate: " + vr.failures());
        return p.withValidation(vr);
    }

    private static FakeWorld fakeWorld() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        FakeWorld fw = new FakeWorld();
        for (var o : env.objects) {
            var b = o.worldBounds();
            for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                    fw.put(x, (int) Math.floor(b.minY()), z, b.minX(), b.minY(), b.minZ(), b.maxX(), b.maxY(), b.maxZ());
        }
        return fw;
    }

    @Test void softActionDeviationPausesAndReleasesInput() {
        // the controller must pause (not fail) for a deviation between maxDeviation and hardDeviation
        var c = new NavigationExecutionController();
        Action[] holder = new Action[1];
        Path p = flatWalkPath(holder);
        FakeWorld fw = fakeWorld();
        c.start(handle(fw, p));
        Action walk = holder[0];
        NavigationExecutionController.Output last = null;
        for (int t = 0; t < 120; t++) {
            ActionTrajectory.Sample s = walk.trajectory().samples().get(Math.min(t, walk.ticks()));
            double z = t < 3 ? s.position().z() : s.position().z() + 1.6;
            last = c.tick(input(fw, state(s.position().x(), s.position().y(), z, s.onGround())));
            if (last.releaseInput()) break;
        }
        assertEquals(NavigationExecutionController.State.PAUSED, c.state(), "soft deviation must PAUSE: " + c.note());
        assertNotNull(last);
        assertTrue(last.releaseInput(), "input must be released on pause");
        assertEquals(0, last.forward());
        assertTrue(c.note().contains("paused"), "note: " + c.note());
    }

    @Test void hardActionDeviationFailsAndReleasesInput() {
        Action[] holder = new Action[1];
        Path p = flatWalkPath(holder);
        FakeWorld fw = fakeWorld();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(fw, p));
        Action walk = holder[0];
        NavigationExecutionController.Output last = null;
        for (int t = 0; t < 120; t++) {
            ActionTrajectory.Sample s = walk.trajectory().samples().get(Math.min(t, walk.ticks()));
            double z = t < 3 ? s.position().z() : s.position().z() + 2.5;
            last = c.tick(input(fw, state(s.position().x(), s.position().y(), z, s.onGround())));
            if (last.releaseInput()) break;
        }
        assertEquals(NavigationExecutionController.State.FAILED, c.state(), "beyond hardDeviation must FAIL: " + c.note());
        assertNotNull(last);
        assertTrue(last.releaseInput());
        assertEquals(0, last.forward());
    }

    @Test void normalTrajectoryStillArrives() {
        Action[] holder = new Action[1];
        Path p = flatWalkPath(holder);
        FakeWorld fw = fakeWorld();
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(fw, p));
        Action walk = holder[0];
        NavigationExecutionController.Output last = null;
        for (int t = 0; t < 120; t++) {
            ActionTrajectory.Sample s = walk.trajectory().samples().get(Math.min(t, walk.ticks()));
            last = c.tick(input(fw, state(s.position().x(), s.position().y(), s.position().z(), s.onGround())));
            if (c.state() == NavigationExecutionController.State.ARRIVED) break;
        }
        assertEquals(NavigationExecutionController.State.ARRIVED, c.state(), "normal walk must arrive: " + c.note());
        assertNotNull(last);
        assertTrue(last.releaseInput());
    }
}
