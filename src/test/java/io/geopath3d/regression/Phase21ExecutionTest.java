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
import io.geopath3d.validation.ValidationResult;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-21: action execution in the Minecraft-free controller. A fake "real player" follows the
 * validated action trajectory tick by tick; the controller must emit the jump only in the jump
 * window, confirm the landing, release all input on failure, and still handle plain paths.
 */
class Phase21ExecutionTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class FakeWorld implements WorldStateSource {
        final Map<Long, io.geopath3d.geometry.Shape3D> blocks = new java.util.concurrent.ConcurrentHashMap<>();
        final Map<Long, ChunkState> states = new java.util.concurrent.ConcurrentHashMap<>();
        long env = 1;
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        static long ck(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }
        FakeWorld() { for (int cx = -2; cx <= 2; cx++) for (int cz = -2; cz <= 2; cz++) states.put(ck(cx, cz), ChunkState.LOADED); }
        void put(int x, int y, int z, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
            blocks.put(k(x, y, z), new io.geopath3d.geometry.BoxShape(
                    io.geopath3d.geometry.AABB.of(minX, minY, minZ, maxX, maxY, maxZ)));
        }
        @Override public ChunkState chunkState(int x, int z) { return states.getOrDefault(ck(x >> 4, z >> 4), ChunkState.LOADED); }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return 0; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static CollisionWorld world(Phase21Fixture.Env env) { return env.world(); }

    private static List<Vector3> waypoints(Action... actions) {
        List<Vector3> pts = new ArrayList<>();
        for (Action a : actions) pts.add(a.start());
        if (actions.length > 0) pts.add(actions[actions.length - 1].end());
        return pts;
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

    private static final class Rig {
        final Phase21Fixture.Env env;
        final CollisionWorld cw;
        final FakeWorld fw;
        final ActionGenerator gen;
        final NavigationExecutionController c = new NavigationExecutionController();

        Rig(Phase21Fixture.Env env) {
            this.env = env;
            this.cw = env.world();
            this.gen = new ActionGenerator(PROFILE, cw);
            this.fw = new FakeWorld();
            // fake world must contain the same floor/obstacles for support queries
            for (var o : env.objects) {
                var b = o.worldBounds();
                for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                    for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                        fw.put(x, (int) Math.floor(b.minY()), z, b.minX(), b.minY(), b.minZ(), b.maxX(), b.maxY(), b.maxZ());
            }
        }
    }

    private static Path validatedPath(Rig rig, Action... actions) {
        List<PathSegment> segs = new ArrayList<>();
        for (Action a : actions) segs.add(PathSegment.ofAction(a));
        Path p = Path.ofWithSegments(waypoints(actions), segs, PROFILE, 1);
        ValidationResult vr = new PathValidator(rig.cw).validate(p);
        assertTrue(vr.valid(), "test path must validate: " + vr.failures());
        return p.withValidation(vr);
    }

    /** Drives a fake player along the action trajectory samples; returns the last output. */
    private static NavigationExecutionController.Output runPath(Rig rig, Path p, boolean[] jumpSeen) {
        rig.c.start(handle(rig.fw, p));
        List<Action> actions = new ArrayList<>();
        for (PathSegment s : p.segments()) actions.add(s.action());
        int actionIdx = 0, tickInAction = 0;
        NavigationExecutionController.Output out = null;
        double px = actions.get(0).start().x(), py = actions.get(0).start().y(), pz = actions.get(0).start().z();
        double vx = 0, vy = 0, vz = 0;
        boolean onGround = true;
        for (int t = 0; t < 400; t++) {
            Action cur = actions.get(Math.min(actionIdx, actions.size() - 1));
            out = rig.c.tick(input(rig.fw, state(px, py, pz, onGround), vx, vy, vz));
            if (out.releaseInput()) break;
            if (out.jump()) jumpSeen[0] = true;
            // advance the fake player by the action's next sample
            ActionTrajectory.Sample next = cur.trajectory().samples().get(Math.min(tickInAction + 1, cur.ticks()));
            vx = next.velocity().x(); vy = next.velocity().y(); vz = next.velocity().z();
            px = next.position().x(); py = next.position().y(); pz = next.position().z();
            onGround = next.onGround();
            tickInAction++;
            if (tickInAction >= cur.ticks()) {
                actionIdx++;
                tickInAction = 0;
                if (actionIdx >= actions.size()) {
                    out = rig.c.tick(input(rig.fw, state(px, py, pz, onGround), vx, vy, vz));
                    break;
                }
            }
        }
        return out;
    }

    @Test void walkAndStepActionsExecuteToArrival() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 20);
        Rig rig = new Rig(env);
        Action up = rig.gen.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 0.5, 1.5), false).action();
        assertNotNull(up);
        assertEquals(ActionKind.STEP_UP, up.kind());
        boolean[] jumped = {false};
        NavigationExecutionController.Output out = runPath(rig, validatedPath(rig, up), jumped);
        assertEquals(NavigationExecutionController.State.ARRIVED, rig.c.state(), rig.c.note());
        assertFalse(jumped[0], "a step-up must not press jump");
        assertTrue(out.releaseInput());
        assertEquals(0, out.forward());
    }

    @Test void jumpActionPressesJumpOnlyOnceAndArrives() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        Rig rig = new Rig(env);
        Action jump = rig.gen.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        assertNotNull(jump);
        assertEquals(ActionKind.JUMP, jump.kind());
        rig.c.start(handle(rig.fw, validatedPath(rig, jump)));
        int jumpTicks = 0;
        int ticks = 0;
        double px = jump.start().x(), py = jump.start().y(), pz = jump.start().z();
        boolean onGround = true;
        double vx = 0, vy = 0, vz = 0;
        NavigationExecutionController.Output out = null;
        while (ticks < 80 && rig.c.state() != NavigationExecutionController.State.ARRIVED) {
            out = rig.c.tick(input(rig.fw, state(px, py, pz, onGround), vx, vy, vz));
            if (out.releaseInput() && rig.c.state() != NavigationExecutionController.State.ARRIVED) break;
            if (out.jump()) jumpTicks++;
            ActionTrajectory.Sample next = jump.trajectory().samples().get(Math.min(ticks + 1, jump.ticks()));
            vx = next.velocity().x(); vy = next.velocity().y(); vz = next.velocity().z();
            px = next.position().x(); py = next.position().y(); pz = next.position().z();
            onGround = next.onGround();
            ticks++;
        }
        assertEquals(NavigationExecutionController.State.ARRIVED, rig.c.state(), rig.c.note());
        assertEquals(1, jumpTicks, "jump must be pressed exactly once in the jump window");
        assertNotNull(out);
    }

    @Test void missedJumpWindowFailsAndReleasesInput() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        Rig rig = new Rig(env);
        Action jump = rig.gen.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        rig.c.start(handle(rig.fw, validatedPath(rig, jump)));
        NavigationExecutionController.Output out = null;
        // the fake player never leaves the ground (jump key ignored): must fail safely
        for (int i = 0; i < 20; i++) {
            out = rig.c.tick(input(rig.fw, state(0.5, F, 0.5, true), 0, 0, 0));
            if (out.releaseInput()) break;
        }
        assertEquals(NavigationExecutionController.State.FAILED, rig.c.state(), rig.c.note());
        assertTrue(out.releaseInput());
        assertTrue(rig.c.note().contains("jump") || rig.c.note().contains("action"), rig.c.note());
    }

    @Test void deviationDuringFlightFails() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        Rig rig = new Rig(env);
        Action jump = rig.gen.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        rig.c.start(handle(rig.fw, validatedPath(rig, jump)));
        NavigationExecutionController.Output out = null;
        for (int i = 0; i < 30; i++) {
            // far away from the validated arc
            out = rig.c.tick(input(rig.fw, state(6.5, F + 5.0, 6.5, false), 0, 1, 0));
            if (out.releaseInput()) break;
        }
        assertEquals(NavigationExecutionController.State.FAILED, rig.c.state(), rig.c.note());
        assertTrue(out.releaseInput());
    }

    @Test void plainPathStillUsesOldStraightLineBehaviour() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        FakeWorld fw = new FakeWorld();
        for (int x = -8; x <= 8; x++) for (int z = -8; z <= 8; z++)
            fw.put(x, 63, z, x, 63, z, x + 1, 64, z + 1);
        MovementProfile plain = MinecraftPlayerProfiles.standing();
        Path p = Path.of(List.of(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5)), plain, 1)
                .withValidation(ValidationResult.ok(1));
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(new NavigationExecutionController.ExecutionHandle(1, p, "world-A", "overworld",
                RegionVersion.capture(fw, "world-A", "overworld", -32, -32, 31, 31),
                new ChunkCoverage(-32, 31, -32, 31, 0, 100, Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED))));
        double x = 0.5;
        NavigationExecutionController.Output out = null;
        for (int i = 0; i < 100 && c.state() != NavigationExecutionController.State.ARRIVED; i++) {
            out = c.tick(input(fw, state(x, F, 0.5, true), 0, 0, 0));
            if (out.releaseInput()) break;
            assertFalse(out.jump(), "no jump on a plain path");
            x += 0.216 * out.forward();
        }
        assertEquals(NavigationExecutionController.State.ARRIVED, c.state(), c.note());
    }

    @Test void actionOutputCarriesSprintAndSneakFlags() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        Rig rig = new Rig(env);
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(2.5, F, 0.5);
        for (io.geopath3d.api.MovementMode mode : new io.geopath3d.api.MovementMode[]{
                io.geopath3d.api.MovementMode.SPRINT, io.geopath3d.api.MovementMode.SNEAK}) {
            Action act = rig.gen.generate(from, to, false, mode).action();
            assertNotNull(act, "mode action generated: " + mode);
            assertEquals(mode.name(), act.params().get("mode"));
            Path p = validatedPath(rig, act);
            rig.c.start(handle(rig.fw, p));
            boolean sawMode = false;
            double px = from.x(), py = from.y(), pz = from.z(), vx = 0, vy = 0, vz = 0;
            boolean onGround = true;
            int tickInAction = 0;
            NavigationExecutionController.Output out = null;
            for (int t = 0; t < 400; t++) {
                out = rig.c.tick(input(rig.fw, state(px, py, pz, onGround), vx, vy, vz));
                if (out.releaseInput()) break;
                if (mode == io.geopath3d.api.MovementMode.SPRINT) {
                    if (out.sprint()) sawMode = true;
                    assertFalse(out.sneak());
                } else {
                    if (out.sneak()) sawMode = true;
                    assertFalse(out.sprint());
                }
                ActionTrajectory.Sample next = act.trajectory().samples().get(Math.min(tickInAction + 1, act.ticks()));
                vx = next.velocity().x(); vy = next.velocity().y(); vz = next.velocity().z();
                px = next.position().x(); py = next.position().y(); pz = next.position().z();
                onGround = next.onGround();
                tickInAction++;
                if (tickInAction >= act.ticks()) {
                    out = rig.c.tick(input(rig.fw, state(px, py, pz, onGround), vx, vy, vz));
                    break;
                }
            }
            assertTrue(sawMode, "controller output must carry the mode flag for " + mode);
            assertNotNull(out);
        }
    }
}
