package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-36: core execution-reliability regressions. These cover the real defects found in the
 * Phase36 audit: recovery plans losing their schedule/dynamic revision, illegal READY_TO_RESUME
 * invalidation, cancelled snapshots that still build, chunk lifecycle changes that did not stop
 * old recovery controls, missing publish-scope chunks silently passing, and airborne continuation
 * yaw mismatching the simulated yaw.
 */
class Phase36ExecutionReliabilityTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        long env = 1;
        long chunkVersion = 1;
        long lifecycle = 0;
        boolean reliable = true;
        World(boolean floor) {
            if (floor) for (int x = -12; x <= 12; x++) for (int z = -12; z <= 12; z++) {
                blocks.put(k(x, 63, z), new io.geopath3d.geometry.BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
            }
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        void bump() { env++; chunkVersion++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(k(x, y, z));
            return sp != null ? sp : SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public long chunkLifecycleVersion(int x, int z) { return lifecycle; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    static class Snap implements RecoverySession.SnapshotSession {
        final World world;
        final int minX, minY, minZ, maxX, maxY, maxZ;
        final IncrementalSnapshotCollector collector;
        boolean complete, cancelled;
        String inconsistency;
        Snap(World world, int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            this.world = world; this.minX = minX; this.minY = minY; this.minZ = minZ;
            this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
            this.collector = new IncrementalSnapshotCollector(world, "world-A", "overworld",
                    minX, minY, minZ, maxX, maxY, maxZ, 100000);
        }
        @Override public boolean collectSlice(int blocks) {
            if (cancelled) return false;
            boolean done = collector.collectSlice(blocks);
            complete = collector.isComplete(); inconsistency = collector.inconsistency();
            return done;
        }
        @Override public boolean isComplete() { return complete && !cancelled; }
        @Override public boolean isCancelled() { return cancelled; }
        @Override public String inconsistency() { return inconsistency; }
        @Override public EnvironmentSnapshot snapshot() { return collector.build().snapshot(); }
        @Override public ChunkCoverage coverage() { return collector.build().coverage(); }
        @Override public RegionVersion completedVersion() { return collector.completedVersion(); }
        @Override public long contentRevision() { return collector.contentRevision(); }
        @Override public void cancel() { cancelled = true; collector.cancel(); }
        @Override public int minX() { return minX; } @Override public int minY() { return minY; }
        @Override public int minZ() { return minZ; } @Override public int maxX() { return maxX; }
        @Override public int maxY() { return maxY; } @Override public int maxZ() { return maxZ; }
    }

    static class Plan implements RecoverySession.PlanHandle {
        final Snap snap;
        final PlayerState start;
        final Vector3 goal;
        boolean done, usable, cancelled;
        Path path;
        TimedPath timedPath;
        long dynRevision = -1;
        String note = "";
        Plan(Snap snap, PlayerState start, Vector3 goal) {
            this.snap = snap; this.start = start; this.goal = goal;
        }
        @Override public boolean done() { return done; }
        @Override public boolean usable() { return usable; }
        @Override public Path path() { return path; }
        @Override public String note() { return note; }
        @Override public RegionVersion version() { return snap.completedVersion(); }
        @Override public long revision() { return snap.contentRevision(); }
        @Override public void cancel() { cancelled = true; }
        @Override public TimedPath timedPath() { return timedPath; }
        @Override public long dynamicRevision() { return dynRevision; }
        void step() {
            if (done || cancelled) return;
            done = true;
            if (!usable) { note = "forced failure"; return; }
            EnvironmentSnapshot env = snap.snapshot();
            CollisionWorld cw = new CollisionWorld(env);
            var profile = MinecraftPlayerProfiles.fromState(start, P,
                    new io.geopath3d.action.SnapshotMotionQuery(env), true);
            var gen = new ActionGenerator(profile, cw);
            var actions = new ArrayList<Action>();
            double x = start.x(), y = start.y(), z = start.z();
            for (int i = 0; i < 20 && Math.abs(goal.x() - x) > 0.3; i++) {
                double nx = x + Math.min(1.0, Math.max(-1.0, goal.x() - x));
                var res = gen.generate(new Vector3(x, y, z), new Vector3(nx, y, z), false);
                if (!res.ok()) { note = "generate failed: " + res.reason(); usable = false; return; }
                actions.add(res.action());
                x = res.action().end().x(); y = res.action().end().y(); z = res.action().end().z();
            }
            List<PathSegment> segs = new ArrayList<>();
            for (Action a : actions) segs.add(PathSegment.ofAction(a));
            List<Vector3> pts = new ArrayList<>();
            pts.add(actions.get(0).start());
            for (Action a : actions) pts.add(a.end());
            Path p = Path.ofWithSegments(pts, segs, profile, snap.contentRevision());
            var vr = new PathValidator(cw).validate(p);
            if (!vr.valid()) { note = "invalid: " + vr.failures(); usable = false; return; }
            path = p.withValidation(vr);
            int totalTicks = 0;
            for (Action a : actions) totalTicks += a.ticks();
            timedPath = TimedPath.of(path, 0, totalTicks, DynamicRevision.current());
            note = "ok";
        }
    }

    static class Ports implements RecoverySession.Ports {
        final World world;
        final List<Plan> plans = new ArrayList<>();
        final List<Snap> snaps = new ArrayList<>();
        Long dynamicRevision = null;
        boolean planUsable = true;
        long planDynRevision = -1;
        boolean timedPath = false;
        Ports(World world) { this.world = world; }
        @Override public EnvironmentSnapshot localSnapshot(PlayerState player) { return null; }
        @Override public RecoverySession.SnapshotSession startLocalSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            while (!s.collectSlice(100000)) { }
            snaps.add(s);
            return s;
        }
        @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            snaps.add(s);
            return s;
        }
        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            Plan p = new Plan((Snap) snapshot, start, goal);
            p.usable = planUsable;
            p.dynRevision = planDynRevision;
            plans.add(p);
            return p;
        }
        @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
            return RegionVersion.capture(world, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        @Override public Long currentDynamicRevision() { return dynamicRevision; }
    }

    private static RecoverySession.RealState rest(World w, double x, double y, double z) {
        PlayerState ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
        return new RecoverySession.RealState(ps, 0, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession.RealState moving(World w, double x, double y, double z, double vx) {
        PlayerState ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
        return new RecoverySession.RealState(ps, vx, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession session(Ports ports) {
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.beginExecution(new Vector3(4.0, F, 0.5), 7, "world-A", "overworld");
        s.setMotion(P);
        return s;
    }

    @Test void timedPathAndDynamicRevisionSurvivePlanningAndAreGatedBeforeResume() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.timedPath = true;
        ports.planDynRevision = 42;
        ports.dynamicRevision = 42L;
        RecoverySession s = session(ports);
        assertTrue(s.invalidate(1, "changed", null, 0));
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        ports.plans.get(0).step();
        var ready = s.tick(3, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.READY_TO_RESUME, ready.state(), ready.detail());
        assertNotNull(ready.timedPath(), "recovery plan must keep its timed schedule");
        assertEquals(42, ready.dynamicRevision(), "recovery plan must keep its dynamic revision");
        // dynamic entities changed before the final commit: must not enter RUNNING
        ports.dynamicRevision = 43L;
        var out = s.tick(4, rest(world, 0.5, F, 0.5), ports);
        assertNotEquals(RecoveryState.RUNNING, out.state(),
                "dynamic revision changed before resume must not be committed");
        assertEquals(RecoveryState.INVALIDATED, out.state(), out.detail());
    }

    @Test void invalidateDuringReadyToResumeUsesBoundedRetryNotHardFail() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(ports);
        s.invalidate(1, "first", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        ports.plans.get(0).step();
        assertEquals(RecoveryState.READY_TO_RESUME, s.tick(3, rest(world, 0.5, F, 0.5), ports).state());
        assertTrue(s.invalidate(4, "second", null, 0));
        var out = s.tick(5, rest(world, 0.5, F, 0.5), ports);
        assertTrue(out.state() == RecoveryState.INVALIDATED || out.state() == RecoveryState.PLANNING,
                "an invalidation at READY_TO_RESUME must retry, not hard-fail: " + out.state() + " " + out.detail());
        // drive the retry to completion
        for (int i = 0; i < 10 && s.state() != RecoveryState.RUNNING; i++) {
            if (s.state() == RecoveryState.PLANNING && !ports.plans.isEmpty()) ports.plans.get(ports.plans.size() - 1).step();
            s.tick(6 + i, rest(world, 0.5, F, 0.5), ports);
        }
        assertEquals(RecoveryState.RUNNING, s.state(), s.failureDetail());
        assertTrue(s.attempts() >= 2, "a second invalidation must use the bounded retry path");
    }

    @Test void cancelledCompletedSnapshotCannotBuildOrPublish() {
        World world = new World(true);
        IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(world, "world-A", "overworld",
                -2, -60, -2, 2, 70, 2, 100000);
        while (!c.collectSlice(100000)) { }
        assertTrue(c.isComplete());
        c.cancel();
        assertFalse(c.isComplete(), "a cancelled collection must never report complete");
        assertThrows(IllegalStateException.class, c::build, "a cancelled collection must not build a snapshot");
    }

    @Test void cancelledSnapshotDuringRecoveryFailsExplicitlyInsteadOfHanging() {
        World world = new World(true);
        Ports ports = new Ports(world) {
            @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
                Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
                s.cancel(); // externally cancelled before the first slice
                snaps.add(s);
                return s;
            }
        };
        RecoverySession s = session(ports);
        s.invalidate(1, "changed", null, 0);
        boolean terminal = false;
        for (int i = 0; i < 60 && !terminal; i++) {
            var out = s.tick(2 + i, rest(world, 0.5, F, 0.5), ports);
            if (s.state() == RecoveryState.FAILED || s.state() == RecoveryState.REPLAN_FAILED) {
                terminal = true;
                assertEquals(ReplanFailureReason.RECOVERY_RETRY_EXHAUSTED, s.failure(), out.detail());
                assertTrue(out.releaseInput());
            }
        }
        assertTrue(terminal, "a permanently cancelled snapshot must end in an explicit bounded failure");
    }

    @Test void envelopeChunkLifecycleChangeStopsOldRecoveryControl() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(ports);
        s.invalidate(1, "changed", null, 0);
        var first = s.tick(2, moving(world, 0.5, F, 0.5, 0.15), ports);
        if (s.state() == RecoveryState.INVALIDATED) first = s.tick(3, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.BRAKING, first.state(), first.detail());
        // the chunk object is replaced (lifecycle change) without any relevant block change
        world.lifecycle++;
        var out = s.tick(4, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.INVALIDATED, out.state(),
                "a chunk lifecycle change in the remaining envelope must stop old controls: " + out.detail());
        assertEquals(0.0, out.forward(), 0.0);
        assertEquals(0.0, out.sideways(), 0.0);
    }

    @Test void verifyPublishRejectsMissingScopedChunks() {
        World world = new World(true);
        RegionVersion start = RegionVersion.capture(world, "world-A", "overworld", 0, 0, 95, 95);
        RegionVersion small = RegionVersion.capture(world, "world-A", "overworld", 0, 0, 31, 31);
        ChunkKey a = new ChunkKey(0, 0);
        ChunkKey b = new ChunkKey(5, 5);
        // start token does not cover chunk b -> reject (the old subset() silently omitted it)
        ReplanTransaction tx = new ReplanTransaction();
        long gen = tx.begin();
        ReplanTransaction.Token tokA = tx.start(gen, small, List.of(a));
        var r1 = tx.verifyPublish(tokA, start, List.of(a, b));
        assertFalse(r1.accepted(), "missing start-scope chunk must not pass the subset check");
        // live token missing a scoped chunk -> reject as CHUNK_UNLOADED
        ReplanTransaction.Token tokAB = tx.start(gen, start, List.of(a, b));
        RegionVersion liveAOnly = start.subset(List.of(a));
        var r2 = tx.verifyPublish(tokAB, liveAOnly, List.of(a, b));
        assertFalse(r2.accepted(), "missing live-scope chunk must not pass the subset check");
        assertEquals(ReplanFailureReason.CHUNK_UNLOADED, r2.failure());
    }

    @Test void airborneContinuationUsesTheSimulatedYaw() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        CollisionWorld cw = env.world();
        ActionGenerator gen = new ActionGenerator(PROFILE, cw);
        Action jump = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        assertNotNull(jump);
        World world = new World(true);
        for (int x = -2; x <= 1; x++) for (int z = 1; z <= 19; z++) {
            world.blocks.put(World.k(x, (int) F, z), new io.geopath3d.geometry.BoxShape(AABB.of(x, F, z, x + 1, F + 1.0, z + 1)));
            world.surfaces.put(World.k(x, (int) F, z), SurfaceProperties.defaultSurface());
        }
        Ports ports = new Ports(world);
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.beginExecution(new Vector3(0.5, F + 1.0, 1.5), 9, "world-A", "overworld");
        s.setMotion(P);
        int tick = 4;
        ActionTrajectory.Sample sample = jump.trajectory().samples().get(tick);
        float actionYaw = Float.parseFloat(jump.params().get("yaw"));
        PlayerState ps = PlayerState.ofMinecraftFeet(sample.position().x(), sample.position().y(), sample.position().z(),
                0.6, 1.8, false, false, false, false, false, false);
        RecoverySession.RealState real = new RecoverySession.RealState(ps, sample.velocity().x(),
                sample.velocity().y(), sample.velocity().z(), actionYaw + 2.0f, false, "world-A", "overworld");
        assertTrue(s.invalidate(1, "mid-air", jump, tick));
        var out = s.tick(2, real, ports);
        if (s.state() == RecoveryState.INVALIDATED) out = s.tick(3, real, ports);
        assertEquals(RecoveryState.AIRBORNE_RECOVERY, out.state(), out.detail());
        assertEquals(actionYaw, out.yawDegrees(), 1e-4,
                "airborne continuation output yaw must equal the yaw used to simulate it");
    }
}
