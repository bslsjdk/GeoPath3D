package io.geopath3d.regression;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.ValidationResult;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-19: execution controller state machine, real-displacement feedback, waypoint arrival,
 * deviation handling, world/version invalidation. Pure runtime layer (no Minecraft).
 */
class Phase19ExecutionControllerTest {
    static final class W implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new ConcurrentHashMap<>();
        final Map<Long, AtomicLong> versions = new ConcurrentHashMap<>();
        long env = 1;
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        void load(int x0, int z0, int x1, int z1) {
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) states.put(ck(cx, cz), ChunkState.LOADED);
        }
        void floor(int x0, int z0, int x1, int z1, double topY) {
            for (int x = x0; x <= x1; x++)
                for (int z = z0; z <= z1; z++)
                    blocks.put(k(x, (int) Math.floor(topY) - 1, z), new BoxShape(AABB.of(x, topY - 1, z, x + 1, topY, z + 1)));
        }
        void bump(int cx, int cz) { versions.computeIfAbsent(ck(cx, cz), k -> new AtomicLong()).incrementAndGet(); env++; }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.UNLOADED); }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { AtomicLong v = versions.get(ck(x >> 4, z >> 4)); return v == null ? 0 : v.get(); }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static PlayerState at(double x, double z, boolean onGround) {
        return PlayerState.ofMinecraftFeet(x, 1.0, z, 0.6, 1.8, onGround, false, false, false, false, false);
    }

    private static Path path(Vector3... pts) {
        MovementProfile profile = MinecraftPlayerProfiles.fromState(at(0.5, 0.5, true));
        Path p = Path.of(List.of(pts), profile, 1);
        return p.withValidation(ValidationResult.ok(1));
    }

    private static NavigationExecutionController.ExecutionHandle handle(W w, Path p) {
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15);
        ChunkCoverage cov = new ChunkCoverage(0, 15, 0, 15, 0, 2,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED));
        return new NavigationExecutionController.ExecutionHandle(1, p, "world-A", "overworld", v, cov);
    }

    private static NavigationExecutionController.Input input(W w, PlayerState p) {
        return new NavigationExecutionController.Input(p, "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15),
                false, true, true, false, System.nanoTime());
    }

    @Test void stateMachineRejectsInvalidTransitions() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        NavigationExecutionController c = new NavigationExecutionController();
        assertEquals(NavigationExecutionController.State.IDLE, c.state());
        assertThrows(IllegalStateException.class, c::pause, "cannot pause from IDLE");
        assertThrows(IllegalStateException.class, () -> c.resume(null, true), "cannot resume from IDLE");
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(5.5, 1.0, 0.5));
        c.start(handle(w, p));
        assertEquals(NavigationExecutionController.State.READY, c.state());
        c.start(handle(w, p)); // restart from READY is allowed (new path)
        c.tick(input(w, at(0.5, 0.5, true)));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        c.pause();
        assertEquals(NavigationExecutionController.State.PAUSED, c.state());
        assertThrows(IllegalStateException.class, c::pause, "cannot pause twice");
        c.stop();
        assertEquals(NavigationExecutionController.State.STOPPED, c.state());
        var out = c.tick(input(w, at(0.5, 0.5, true)));
        assertTrue(out.releaseInput());
        assertEquals(0, out.forward());
    }

    @Test void walksStraightLineToGoalWithRealDisplacement() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        double x = 0.5;
        NavigationExecutionController.Output out = null;
        int ticks = 0;
        while (c.state() != NavigationExecutionController.State.ARRIVED && ticks++ < 200) {
            out = c.tick(input(w, at(x, 0.5, true)));
            if (c.state() == NavigationExecutionController.State.ARRIVED) break;
            assertFalse(out.releaseInput());
            // simulate real movement: ~0.216 blocks/tick while pressing forward (measured ~4.317 b/s)
            x += 0.216 * out.forward();
        }
        assertEquals(NavigationExecutionController.State.ARRIVED, c.state(), "must arrive: " + c.note());
        assertTrue(out.releaseInput());
        assertEquals(0, out.forward());
        assertTrue(x > 6.0, "player really moved, x=" + x);
    }

    @Test void waypointAdvanceAndTurn() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(3.5, 1.0, 0.5), new Vector3(3.5, 1.0, 4.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        double x = 0.5, z = 0.5;
        int idxBefore = c.currentWaypointIndex();
        for (int i = 0; i < 30; i++) {
            var out = c.tick(input(w, at(x, z, true)));
            if (out.releaseInput()) break;
            double dx = Math.sin(Math.toRadians(-out.yawDegrees())) * 0.216 * out.forward();
            double dz = Math.cos(Math.toRadians(out.yawDegrees())) * 0.216 * out.forward();
            x += dx; z += dz;
        }
        assertTrue(c.currentWaypointIndex() > idxBefore, "first waypoint passed, index=" + c.currentWaypointIndex());
        for (int i = 0; i < 80 && c.state() != NavigationExecutionController.State.ARRIVED; i++) {
            var out = c.tick(input(w, at(x, z, true)));
            if (out.releaseInput()) break;
            x += Math.sin(Math.toRadians(-out.yawDegrees())) * 0.216 * out.forward();
            z += Math.cos(Math.toRadians(out.yawDegrees())) * 0.216 * out.forward();
        }
        assertEquals(NavigationExecutionController.State.ARRIVED, c.state(), c.note());
    }

    @Test void pressingInputWithoutRealMovementDoesNotCountAsProgress() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        // player does not move at all (e.g. blocked by invisible force)
        for (int i = 0; i < 60; i++) c.tick(input(w, at(0.5, 0.5, true)));
        assertEquals(NavigationExecutionController.State.FAILED, c.state(), "stuck must fail");
        assertTrue(c.note().contains("no progress"));
        var out = c.tick(input(w, at(0.5, 0.5, true)));
        assertTrue(out.releaseInput());
    }

    @Test void frontBlockedFailsAndReleasesInput() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        var out = c.tick(new NavigationExecutionController.Input(at(0.5, 0.5, true), "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), true, true, true, false, 0));
        assertEquals(NavigationExecutionController.State.FAILED, c.state());
        assertTrue(out.releaseInput());
        assertEquals(0, out.forward());
    }

    @Test void deviationPausesThenFailsBeyondRecovery() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        // move off the path sideways 1.2 blocks (beyond maxDeviation 1.0, below hardDeviation 2.0)
        NavigationExecutionController.Output out = null;
        for (int i = 0; i < 10 && c.isActive(); i++)
            out = c.tick(input(w, at(1.5, 1.7, true)));
        assertEquals(NavigationExecutionController.State.PAUSED, c.state(), "off-path pauses for revalidation");
        assertTrue(out.releaseInput());
        // far off path -> FAILED
        NavigationExecutionController c2 = new NavigationExecutionController();
        c2.start(handle(w, p));
        out = c2.tick(input(w, at(1.5, 3.0, true)));
        assertEquals(NavigationExecutionController.State.FAILED, c2.state());
        assertTrue(c2.note().contains("off path"));
    }

    @Test void worldVersionChangeStalesAndReleasesInput() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        c.tick(input(w, at(0.5, 0.5, true)));
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        w.bump(0, 0); // block change in region
        var out = c.tick(input(w, at(0.7, 0.5, true)));
        assertEquals(NavigationExecutionController.State.STALE, c.state());
        assertTrue(out.releaseInput());
        assertEquals(0, out.forward());
    }

    @Test void worldSwitchAndDimensionChangeStale() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        var out = c.tick(new NavigationExecutionController.Input(at(0.5, 0.5, true), "world-B", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), false, true, true, false, 0));
        assertEquals(NavigationExecutionController.State.STALE, c.state());
        assertTrue(out.releaseInput());

        NavigationExecutionController c2 = new NavigationExecutionController();
        c2.start(handle(w, p));
        var out2 = c2.tick(new NavigationExecutionController.Input(at(0.5, 0.5, true), "world-A", "the_nether",
                RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), false, true, true, false, 0));
        assertEquals(NavigationExecutionController.State.STALE, c2.state());
        assertTrue(out2.releaseInput());
    }

    @Test void manualTakeoverAndIneligiblePlayerStop() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        var out = c.tick(new NavigationExecutionController.Input(at(0.5, 0.5, true), "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), false, true, true, true, 0));
        assertEquals(NavigationExecutionController.State.STOPPED, c.state());
        assertTrue(out.releaseInput());
        NavigationExecutionController c2 = new NavigationExecutionController();
        c2.start(handle(w, p));
        var out2 = c2.tick(input(w, at(0.5, 0.5, false)));
        assertEquals(NavigationExecutionController.State.FAILED, c2.state());
        assertTrue(out2.releaseInput());
    }

    @Test void pausedCanResumeAfterRevalidation() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        c.tick(input(w, at(0.5, 0.5, true)));
        c.pause();
        c.resume(RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), true);
        assertEquals(NavigationExecutionController.State.RUNNING, c.state());
        c.pause();
        w.bump(0, 0);
        c.resume(RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15), true);
        assertEquals(NavigationExecutionController.State.STALE, c.state(), "resume with changed version stales");
    }

    @Test void arrivalRequiresGroundAndSupport() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(6.5, 1.0, 0.5));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(w, p));
        // at goal horizontally but airborne: must not arrive
        c.tick(input(w, at(0.5, 0.5, true)));
        var out = c.tick(input(w, at(6.5, 0.5, false)));
        assertNotEquals(NavigationExecutionController.State.ARRIVED, c.state());
    }

    @Test void controllerFailsAndReleasesInputForAllIneligibleStates() {
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        boolean[][] flags = {
                {true, false, false, false, false},
                {false, true, false, false, false},
                {false, false, true, false, false},
                {false, false, false, true, false},
                {false, false, false, false, true}
        };
        for (boolean[] f : flags) {
            NavigationExecutionController c = new NavigationExecutionController();
            Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(5.5, 1.0, 0.5));
            c.start(handle(w, p));
            PlayerState ineligible = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8,
                    true, f[0], f[1], f[2], f[3], f[4]);
            NavigationExecutionController.Input in = input(w, ineligible);
            NavigationExecutionController.Output out = c.tick(in);
            assertEquals(NavigationExecutionController.State.FAILED, c.state(),
                    "ineligible state must fail explicitly: " + java.util.Arrays.toString(f));
            assertTrue(out.releaseInput());
            assertEquals(0.0, out.forward());
            assertEquals(0.0, out.sideways());
            assertFalse(out.jump());
        }
    }

    @Test void randomizedIneligibleStatesNeverProduceControl() {
        java.util.Random rnd = new java.util.Random(20270102L);
        W w = new W(); w.load(0, 0, 15, 15); w.floor(0, 0, 15, 15, 1.0);
        for (int i = 0; i < 64; i++) {
            boolean[] f = {false, false, false, false, false};
            int set = 1 + rnd.nextInt(5);
            for (int j = 0; j < set; j++) f[rnd.nextInt(5)] = true;
            NavigationExecutionController c = new NavigationExecutionController();
            Path p = path(new Vector3(0.5, 1.0, 0.5), new Vector3(5.5, 1.0, 0.5));
            c.start(handle(w, p));
            PlayerState ineligible = PlayerState.ofMinecraftFeet(0.5 + rnd.nextDouble() * 0.2, 1.0,
                    0.5 + rnd.nextDouble() * 0.2, 0.6, 1.8, true, f[0], f[1], f[2], f[3], f[4]);
            NavigationExecutionController.Output out = c.tick(input(w, ineligible));
            String tag = "case=" + i + " flags=" + java.util.Arrays.toString(f);
            assertEquals(NavigationExecutionController.State.FAILED, c.state(), tag);
            assertTrue(out.releaseInput(), tag);
            assertEquals(0.0, out.forward(), tag);
            assertEquals(0.0, out.sideways(), tag);
            assertFalse(out.jump(), tag);
        }
    }
}
