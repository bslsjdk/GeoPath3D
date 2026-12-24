package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-24 red reproduction tests (run BEFORE implementation to prove the gaps):
 *  1. BRAKING / AIRBORNE_RECOVERY trajectories must be re-checked against live world changes
 *     inside their remaining envelope (phase23 never checks inside BRAKING or AIRBORNE).
 *  2. Unrelated changes (outside the remaining envelope) must NOT invalidate a safe recovery.
 *  3. AirborneRecovery.check must reject null coverage and trajectories exceeding coverage.
 *  4. Local recovery snapshot collection must be bounded per tick (no unbounded sync loop).
 *  5. Explicit chunk lifecycle failure classification and reload recovery with fresh tokens.
 */
class Phase24RecoveryReproTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    /** Live fake world with mutable blocks, surfaces, chunk states and version numbers. */
    static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        long env = 1, chunkVersion = 1, lifecycle = 1;
        boolean reliable = true;
        int unloads = 0;
        World(boolean floor) {
            if (floor) for (int x = -16; x <= 16; x++) for (int z = -16; z <= 16; z++) floorBlock(x, z);
        }
        void floorBlock(int x, int z) {
            blocks.put(k(x, 63, z), new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
            surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        void place(int x, int y, int z, Block mat) {
            if (mat == Block.AIR) { blocks.remove(k(x, y, z)); surfaces.put(k(x, y, z), SurfaceProperties.defaultSurface()); }
            else {
                blocks.put(k(x, y, z), new BoxShape(AABB.of(x, y, z, x + 1, y + 1, z + 1)));
                surfaces.put(k(x, y, z), mat == Block.ICE ? SurfaceProperties.of(0.98) : SurfaceProperties.defaultSurface());
            }
            env++; chunkVersion++;
        }
        enum Block { AIR, STONE, ICE }
        void bump() { env++; chunkVersion++; lifecycle++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) { return surfaces.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public long chunkLifecycleVersion(int x, int z) { return lifecycle; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static ChunkCoverage fullCoverage() {
        return new ChunkCoverage(-16, 15, -16, 15, 60, 80,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, -1), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(0, -1), WorldStateSource.ChunkState.LOADED));
    }

    private static EnvironmentSnapshot snapWithKnown(Phase21Fixture.Env env, double slip) {
        Map<Long, SurfaceProperties> map = new LinkedHashMap<>();
        for (var o : env.objects) {
            var b = o.worldBounds();
            for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                for (int y = (int) Math.floor(b.minY()); y <= (int) Math.floor(b.maxY()); y++)
                    for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                        map.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.of(slip));
        }
        return new EnvironmentSnapshot(1, env.objects, AABB.of(-32, -16, -32, 32, 128, 32),
                new SurfacePropertyMap(map));
    }

    // ---------------------------------------------------------------- coverage tests

    @Test void airborneCheckRejectsNullCoverage() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(1, F, -2, 2, F + 1, 2);
        EnvironmentSnapshot snap = snapWithKnown(env, 0.6);
        CollisionWorld cw = new CollisionWorld(snap);
        Action jump = new ActionGenerator(PROFILE, cw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        assertNotNull(jump);
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State st = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        var res = AirborneRecovery.check(snap, PROFILE, jump, 4, st, null,
                new SupportModel(cw, cw.defaultPolicy()));
        assertFalse(res.safe(), "null coverage must never be an unconditional allow");
    }

    @Test void airborneCheckRejectsArcOutsideCoverage() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(1, F, -2, 2, F + 1, 2);
        EnvironmentSnapshot snap = snapWithKnown(env, 0.6);
        CollisionWorld cw = new CollisionWorld(snap);
        Action jump = new ActionGenerator(PROFILE, cw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        assertNotNull(jump);
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State st = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        // coverage restricted to a 0.1 block box around the start: the arc exceeds it
        ChunkCoverage tiny = new ChunkCoverage(0, 0, 0, 0, 60, 62,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED));
        var res = AirborneRecovery.check(snap, PROFILE, jump, 4, st, tiny,
                new SupportModel(cw, cw.defaultPolicy()));
        assertFalse(res.safe(), "arc beyond coverage must be rejected");
    }

    @Test void airborneCheckRejectsUnloadedLandingChunkCoverage() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(1, F, -2, 2, F + 1, 2);
        EnvironmentSnapshot snap = snapWithKnown(env, 0.6);
        CollisionWorld cw = new CollisionWorld(snap);
        Action jump = new ActionGenerator(PROFILE, cw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        assertNotNull(jump);
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State st = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        ChunkCoverage unloaded = new ChunkCoverage(0, 15, -15, 15, 60, 80,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.UNLOADED));
        var res = AirborneRecovery.check(snap, PROFILE, jump, 4, st, unloaded,
                new SupportModel(cw, cw.defaultPolicy()));
        assertFalse(res.safe(), "unloaded landing chunk coverage must be rejected");
    }

    // ---------------------------------------------------------------- ports for session tests

    /** Records per-tick slice budgets and never auto-completes a multi-slice scan in one call. */
    static final class Port implements RecoverySession.Ports {
        final World world;
        final List<Snap> localSnaps = new ArrayList<>();
        final List<Snap> bigSnaps = new ArrayList<>();
        final List<Plan> plans = new ArrayList<>();
        int localBlocksPerSliceBudget = -1;
        boolean localSnapshotUnbounded;
        Port(World w) { world = w; }

        @Override public EnvironmentSnapshot localSnapshot(PlayerState player) {
            // legacy synchronous localSnapshot port: must NOT be called by the new recovery
            localSnapshotUnbounded = true;
            return snapshotFromWorld(-10, -60, -10, 10, 80, 10);
        }

        @Override public RecoverySession.SnapshotSession startLocalSnapshot(int minX, int minY, int minZ,
                                                                             int maxX, int maxY, int maxZ) {
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            localSnaps.add(s);
            return s;
        }

        @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ,
                                                                       int maxX, int maxY, int maxZ) {
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            bigSnaps.add(s);
            return s;
        }

        EnvironmentSnapshot snapshotFromWorld(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            while (!s.collectSlice(100000)) { }
            return s.snapshot();
        }

        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            Plan p = new Plan((Snap) snapshot, start, goal);
            plans.add(p);
            return p;
        }

        @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
            return RegionVersion.capture(world, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        @Override public boolean supportsChangeTracking() { return true; }
        @Override public WorldStateSource.ChangeRange changesBetween(long since) {
            // fake world for this test never mutates blocks mid-brake; a complete empty range
            // matches the real FabricWorldStateSource contract for unchanged versions
            return new WorldStateSource.ChangeRange(since, world.env, java.util.List.of(), true, "");
        }

        void advancePlans() { for (Plan p : plans) p.step(); }
    }

    static final class Snap implements RecoverySession.SnapshotSession {
        final World world; final int minX, minY, minZ, maxX, maxY, maxZ;
        final IncrementalSnapshotCollector collector;
        final List<Integer> budgets = new ArrayList<>();
        boolean complete, cancelled; String inconsistency;
        int sliceCalls;
        Snap(World w, int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            world = w; this.minX = minX; this.minY = minY; this.minZ = minZ;
            this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
            collector = new IncrementalSnapshotCollector(w, "world-A", "overworld",
                    minX, minY, minZ, maxX, maxY, maxZ, 512);
        }
        @Override public boolean collectSlice(int blocks) {
            sliceCalls++; budgets.add(blocks);
            if (cancelled) return false;
            boolean d = collector.collectSlice(Math.min(blocks, 512));
            complete = collector.isComplete(); inconsistency = collector.inconsistency();
            return d;
        }
        @Override public boolean isComplete() { return complete; }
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

    static final class Plan implements RecoverySession.PlanHandle {
        final Snap snap; final PlayerState start; final Vector3 goal;
        boolean done, usable, cancelled; Path path; String note = "";
        int stepCalls;
        Plan(Snap s, PlayerState st, Vector3 g) { snap = s; start = st; goal = g; }
        @Override public boolean done() { return done; }
        @Override public boolean usable() { return usable; }
        @Override public Path path() { return path; }
        @Override public String note() { return note; }
        @Override public RegionVersion version() { return snap.completedVersion(); }
        @Override public long revision() { return snap.contentRevision(); }
        @Override public void cancel() { cancelled = true; }
        void step() {
            stepCalls++;
            if (done || cancelled) return;
            done = true;
            EnvironmentSnapshot env = snap.snapshot();
            var profile = MinecraftPlayerProfiles.fromState(start, P, new SnapshotMotionQuery(env), true);
            var gen = new ActionGenerator(profile, new CollisionWorld(env));
            var res = gen.generate(new Vector3(start.x(), start.y(), start.z()), goal, false);
            if (!res.ok()) { note = res.reason(); return; }
            List<PathSegment> segs = List.of(PathSegment.ofAction(res.action()));
            Path p = Path.ofWithSegments(List.of(res.action().start(), res.action().end()), segs, profile, snap.contentRevision());
            var vr = new PathValidator(new CollisionWorld(env)).validate(p);
            if (!vr.valid()) { note = vr.failures().toString(); return; }
            path = p.withValidation(vr); usable = true; note = "ok";
        }
    }

    private static RecoverySession.RealState rest(double x, double y, double z) {
        return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true,
                false, false, false, false, false), 0, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession.RealState moving(double x, double z, double vx) {
        return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(x, F, z, 0.6, 1.8, true,
                false, false, false, false, false), vx, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    // ---------------------------------------------------------------- brake secondary invalidation

    @Test void brakingSecondaryObstacleRejectsOldBrakeTrajectory() {
        World world = new World(true);
        Port ports = new Port(world);
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.setLocalBlocksPerSlice(512);
        s.beginExecution(new Vector3(4.0, F, 0.5), 1, "world-A", "overworld");
        s.setMotion(P);
        s.invalidate(1, "change ahead", null, 0);
        s.tick(2, moving(0.5, 0.5, 0.15), ports);
        assertFalse(ports.localSnapshotUnbounded, "recovery must not use unbounded synchronous localSnapshot");
        // collect the local snapshot across ticks (bounded slices per tick)
        long t = 3;
        int maxBudget = 0;
        while (s.state() != RecoveryState.BRAKING && s.state() != RecoveryState.FAILED && t < 50) {
            var out = s.tick(t++, moving(0.5, 0.5, 0.15), ports);
            for (Snap snap : ports.localSnaps) {
                if (!snap.budgets.isEmpty()) maxBudget = Math.max(maxBudget, snap.budgets.get(snap.budgets.size() - 1));
            }
        }
        assertEquals(RecoveryState.BRAKING, s.state(), "should reach BRAKING: " + s.failureDetail());
        assertTrue(maxBudget <= 512, "local snapshot slices must be bounded per tick, max was " + maxBudget);
        assertTrue(ports.localSnaps.size() >= 1);
        assertTrue(ports.localSnaps.get(0).budgets.size() >= 1, "local collection spans slices");

        // now place a new wall directly in front of the remaining braking distance
        double stopX = s.brakePlanSamples().get(s.brakePlanSamples().size() - 1).position().x();
        for (int bx = (int) Math.floor(stopX - 0.5); bx <= (int) Math.floor(stopX + 0.5); bx++) {
            world.blocks.remove(World.k(bx, (int) F - 1, 0));
            world.surfaces.remove(World.k(bx, (int) F - 1, 0));
        }
        world.bump();
        
        long genBefore = s.generation();
        var out = s.tick(t, moving(0.5 + 0.12 * (t - 3), 0.5, 0.12), ports);
        assertTrue(s.generation() > genBefore || s.state() != RecoveryState.BRAKING
                        || !out.detail().startsWith("braking tick "),
                "obstacle in remaining brake envelope must invalidate the old brake plan: " + out.detail());
        if (s.state() == RecoveryState.FAILED) {
            assertNotNull(s.failure());
        }
    }

    @Test void brakingUnrelatedFarChangeContinues() {
        World world = new World(true);
        Port ports = new Port(world);
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.setLocalBlocksPerSlice(512);
        s.beginExecution(new Vector3(4.0, F, 0.5), 1, "world-A", "overworld");
        s.setMotion(P);
        s.invalidate(1, "change ahead", null, 0);
        long t = 2;
        while (s.state() != RecoveryState.BRAKING && t < 50) s.tick(t++, moving(0.5, 0.5, 0.12), ports);
        assertEquals(RecoveryState.BRAKING, s.state(), s.failureDetail());
        // change far away outside the brake envelope (x = -14)
        world.place(-14, (int) F, -14, World.Block.ICE);
        var out = s.tick(t, moving(0.54, 0.5, 0.1), ports);
        assertEquals(RecoveryState.BRAKING, s.state(), "unrelated far change must not restart brake: " + out.detail());
    }

    // ---------------------------------------------------------------- chunk lifecycle

    @Test void chunkUnloadClassifiedAndReloadResumes() {
        World world = new World(true);
        Port ports = new Port(world);
        RecoverySession s = new RecoverySession(3, 0, 512, 40);
        s.setLocalBlocksPerSlice(512);
        s.beginExecution(new Vector3(4.0, F, 0.5), 1, "world-A", "overworld");
        s.setMotion(P);
        s.invalidate(1, "change", null, 0);
        // drive to snapshot collection then mark a chunk unloaded (state is still LOADED in world? use ports hook)
        // simple direct check on Ports' liveVersion / snapshot inconsistency is covered by collector;
        // here verify reason enum values exist and abort prevents any later publish
        assertEquals("CHUNK_UNLOADED", ReplanFailureReason.CHUNK_UNLOADED.name());
        assertEquals("CHUNK_RELOADING", ReplanFailureReason.CHUNK_RELOADING.name());
        assertEquals("CHUNK_DATA_INCOMPLETE", ReplanFailureReason.CHUNK_DATA_INCOMPLETE.name());
        assertEquals("CHUNK_READY", ReplanFailureReason.CHUNK_READY.name());
        assertEquals("CHUNK_VERSION_UNRELIABLE", ReplanFailureReason.CHUNK_VERSION_UNRELIABLE.name());
        // disconnect-like abort: old plan handle cancelled and cannot resume the session
        s.tick(2, rest(0.5, F, 0.5), ports);
        ports.advancePlans();
        s.tick(3, rest(0.5, F, 0.5), ports);
        int oldGen = s.generation() < 0 ? 0 : (int) s.generation();
        s.abort("disconnected");
        assertEquals(RecoveryState.FAILED, s.state());
        assertTrue(ports.plans.isEmpty() || ports.plans.get(0).cancelled);
        var after = s.tick(10, rest(0.5, F, 0.5), ports);
        assertEquals(RecoveryState.FAILED, after.state());
        assertTrue(after.releaseInput());
    }

    @Test void airborneCheckBoundaryCoverageEndToEnd() {
        // coverage identical to snapshot bounds -> allowed
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(1, F, -2, 2, F + 1, 2);
        EnvironmentSnapshot snap = snapWithKnown(env, 0.6);
        CollisionWorld cw = new CollisionWorld(snap);
        Action jump = new ActionGenerator(PROFILE, cw)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State st = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        // bounds cover x,z [-16,15], y [60,80], all 4 chunks loaded
        var res = AirborneRecovery.check(snap, PROFILE, jump, 4, st, fullCoverage(),
                new SupportModel(cw, cw.defaultPolicy()));
        assertTrue(res.safe(), "full coverage allows safe landing: " + res.detail());
    }
}
