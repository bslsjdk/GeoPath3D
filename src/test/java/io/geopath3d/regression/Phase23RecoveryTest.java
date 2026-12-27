package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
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

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-23: the recovery session drives invalidation -> braking/airborne -> snapshot -> plan ->
 * safe commit -> RUNNING with strict conditions, bounded retries, concrete failure reasons and
 * generation gating. Uses fake ports; all planning/simulation is real core code.
 */
class Phase23RecoveryTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    /** Live fake world: flat floor with surface properties and a mutable environment version. */
    static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        long env = 1;
        long chunkVersion = 1;
        boolean reliable = true;
        World(boolean floor) {
            if (floor) for (int x = -12; x <= 12; x++) for (int z = -12; z <= 12; z++) {
                blocks.put(k(x, 63, z), new io.geopath3d.geometry.BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
            }
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        void setFloor(int x, int z, SurfaceProperties sp) {
            surfaces.put(k(x, 63, z), sp);
            env++; chunkVersion++;
        }
        void bump() { env++; chunkVersion++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        boolean airKnown = true;
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(k(x, y, z));
            if (sp != null) return sp;
            // air blocks carry neutral known properties like the real Fabric source
            return airKnown ? SurfaceProperties.defaultSurface() : null;
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    /** Fake snapshot session over the live world (reads real data at collection time). */
    private static class Snap implements RecoverySession.SnapshotSession {
        final World world;
        final int minX, minY, minZ, maxX, maxY, maxZ;
        final IncrementalSnapshotCollector collector;
        boolean complete;
        String inconsistency;
        Snap(World world, int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            this.world = world;
            this.minX = minX; this.minY = minY; this.minZ = minZ;
            this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
            this.collector = new IncrementalSnapshotCollector(world, "world-A", "overworld",
                    minX, minY, minZ, maxX, maxY, maxZ, 100000);
        }
        @Override public boolean collectSlice(int blocks) {
            boolean done = collector.collectSlice(blocks);
            complete = collector.isComplete();
            inconsistency = collector.inconsistency();
            return done;
        }
        @Override public boolean isComplete() { return complete; }
        @Override public String inconsistency() { return inconsistency; }
        @Override public EnvironmentSnapshot snapshot() { return collector.build().snapshot(); }
        @Override public ChunkCoverage coverage() { return collector.build().coverage(); }
        @Override public RegionVersion completedVersion() { return collector.completedVersion(); }
        @Override public long contentRevision() { return collector.contentRevision(); }
        @Override public void cancel() { collector.cancel(); }
        @Override public int minX() { return minX; } @Override public int minY() { return minY; } @Override public int minZ() { return minZ; }
        @Override public int maxX() { return maxX; } @Override public int maxY() { return maxY; } @Override public int maxZ() { return maxZ; }
    }

    /** Fake async plan: complete after `delayTicks`; plans on the snapshot with the action model. */
    private static final class Plan implements RecoverySession.PlanHandle {
        final Snap snap;
        final PlayerState start;
        final Vector3 goal;
        final long generation;
        final int delay;
        boolean forceFail;
        int ticks;
        boolean done, usable, cancelled;
        Path path;
        String note = "";
        Plan(Snap snap, PlayerState start, Vector3 goal, long generation, int delay) {
            this.snap = snap; this.start = start; this.goal = goal; this.generation = generation; this.delay = delay;
        }
        @Override public boolean done() { return done; }
        @Override public boolean usable() { return usable; }
        @Override public Path path() { return path; }
        @Override public String note() { return note; }
        @Override public RegionVersion version() { return snap.completedVersion(); }
        @Override public long revision() { return snap.contentRevision(); }
        @Override public void cancel() { cancelled = true; }
        void step() {
            if (done || cancelled) return;
            if (++ticks < delay) return;
            done = true;
            if (forceFail) { note = "forced planning failure"; return; }
            EnvironmentSnapshot env = snap.snapshot();
            CollisionWorld cw = new CollisionWorld(env);
            var profile = MinecraftPlayerProfiles.fromState(start, P,
                    new io.geopath3d.action.SnapshotMotionQuery(env), true);
            var gen = new ActionGenerator(profile, cw);
            var actions = new ArrayList<Action>();
            double x = start.x(), y = start.y(), z = start.z();
            // greedy straight walk along +x to the goal (the test goals are on the same floor)
            for (int i = 0; i < 20 && Math.abs(goal.x() - x) > 0.3; i++) {
                double nx = x + Math.min(1.0, Math.max(-1.0, goal.x() - x));
                var res = gen.generate(new Vector3(x, y, z), new Vector3(nx, y, z), false);
                if (!res.ok()) { note = "generate failed: " + res.reason(); return; }
                actions.add(res.action());
                x = res.action().end().x(); y = res.action().end().y(); z = res.action().end().z();
            }
            if (actions.isEmpty()) { note = "no actions"; return; }
            List<PathSegment> segs = new ArrayList<>();
            for (Action a : actions) segs.add(PathSegment.ofAction(a));
            List<Vector3> pts = new ArrayList<>();
            pts.add(actions.get(0).start());
            for (Action a : actions) pts.add(a.end());
            Path p = Path.ofWithSegments(pts, segs, profile, snap.contentRevision());
            var vr = new PathValidator(cw).validate(p);
            if (!vr.valid()) { note = "invalid: " + vr.failures(); return; }
            path = p.withValidation(vr);
            usable = true;
            note = "ok";
        }
    }

    private static final class Ports implements RecoverySession.Ports {
        final World world;
        final List<Plan> plans = new ArrayList<>();
        final List<Snap> snaps = new ArrayList<>();
        int planDelay = 1;
        int snapshotSlices = 1; // >1 delays snapshot completion to exercise moving-player checks
        boolean planFails;
        boolean forcePlanFail;
        Ports(World world) { this.world = world; }
        @Override public EnvironmentSnapshot localSnapshot(PlayerState player) {
            var snap = new Snap(world, -10, -60, -10, 10, 80, 10);
            while (!snap.collectSlice(100000)) { }
            return snap.snapshot();
        }
        @Override public RecoverySession.SnapshotSession startLocalSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            // Phase-23 fake world: scan the tiny local region in one fake collector pass (Phase 24
            // production slices are verified in Phase24RecoveryReproTest). The session still
            // re-reads the real player state from the finished snapshot.
            Snap s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ) {
                @Override public boolean collectSlice(int blocks) { return super.collectSlice(100000); }
            };
            snaps.add(s);
            return s;
        }
        @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            var s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
            if (snapshotSlices > 1) {
                final int needed = snapshotSlices;
                final Snap self = s;
                s = new Snap(world, minX, minY, minZ, maxX, maxY, maxZ) {
                    int calls;
                    @Override public boolean collectSlice(int blocks) {
                        if (++calls < needed) return false;
                        return super.collectSlice(blocks);
                    }
                };
            }
            snaps.add(s);
            return s;
        }
        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            Snap s = (Snap) snapshot;
            // force a failure by making the goal unreachable if requested
            Vector3 g = planFails ? new Vector3(goal.x(), goal.y() + 50, goal.z()) : goal;
            Plan p = new Plan(s, start, g, generation, planDelay);
            p.forceFail = forcePlanFail;
            plans.add(p);
            return p;
        }
        @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
            return RegionVersion.capture(world, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        void advancePlans() { for (Plan p : plans) p.step(); }
    }

    private static RecoverySession.RealState rest(World w, double x, double y, double z) {
        PlayerState ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
        return new RecoverySession.RealState(ps, 0, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession.RealState moving(World w, double x, double y, double z, double vx) {
        PlayerState ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
        return new RecoverySession.RealState(ps, vx, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession session(World world, Ports ports) {
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.beginExecution(new Vector3(4.0, F, 0.5), 7, "world-A", "overworld");
        s.setMotion(P);
        return s;
    }

    @Test void restInvalidationReplansFromNewSnapshotAndResumes() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        assertTrue(s.invalidate(1, "corridor changed", null, 0));
        var out = s.tick(2, rest(world, 0.5, F, 0.5), ports);
        // first tick collects snapshot and submits the plan
        assertEquals(RecoveryState.PLANNING, s.state(), out.detail());
        assertEquals(1, ports.snaps.size());
        // next tick: plan not done yet -> still PLANNING; then complete it
        s.tick(3, rest(world, 0.5, F, 0.5), ports);
        ports.advancePlans();
        var ready = s.tick(4, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.READY_TO_RESUME, ready.state(), ready.detail());
        assertNotNull(ready.readyPath());
        assertEquals(1, ready.generation());
        // final commit: still at rest, version unchanged -> RUNNING with the new path
        var resumed = s.tick(5, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.RUNNING, resumed.state(), resumed.detail());
        assertNotNull(resumed.readyPath());
        assertEquals(0.5, resumed.readyPath().start().x(), 1e-9, "new path starts at the real rest position");
        assertEquals(ready.generation(), resumed.generation());
    }

    @Test void movingPlayerBrakesThenReplans() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "material changed under feet", null, 0);
        var first = s.tick(2, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.BRAKING, s.state(), first.detail());
        // follow the validated brake trajectory until it ends
        var brakeSamples = s.brakePlanSamples();
        assertNotNull(brakeSamples);
        int n = brakeSamples.size();
        for (int i = 1; i < n; i++) {
            var sample = brakeSamples.get(i);
            var real = new RecoverySession.RealState(
                    PlayerState.ofMinecraftFeet(sample.position().x(), sample.position().y(), sample.position().z(),
                            0.6, 1.8, true, false, false, false, false, false),
                    sample.velocity().x(), sample.velocity().y(), sample.velocity().z(), 0f, false,
                    "world-A", "overworld");
            s.tick(2 + i, real, ports);
        }
        // brake finished: either SNAPSHOT_REFRESH/PLANNING or waiting for a plan
        assertTrue(s.state() == RecoveryState.SNAPSHOT_REFRESH || s.state() == RecoveryState.PLANNING,
                "after braking the session must move to snapshot/planning, was " + s.state());
        var last = brakeSamples.get(n - 1);
        var restReal = new RecoverySession.RealState(
                PlayerState.ofMinecraftFeet(last.position().x(), last.position().y(), last.position().z(),
                        0.6, 1.8, true, false, false, false, false, false),
                last.velocity().x(), last.velocity().y(), last.velocity().z(), 0f, false, "world-A", "overworld");
        // drive the snapshot/plan to completion
        long t = 100;
        for (int i = 0; i < 10 && s.state() != RecoveryState.RUNNING; i++) {
            s.tick(t++, restReal, ports);
            ports.advancePlans();
            if (s.state() == RecoveryState.READY_TO_RESUME) {
                s.tick(t++, restReal, ports);
                break;
            }
        }
        assertEquals(RecoveryState.RUNNING, s.state(), s.failureDetail());
        assertEquals(last.position().x(), ports.plans.get(0).start.x(), 1e-9,
                "the new plan must start from the real rest position after braking");
    }

    @Test void brakeFailureReportsConcreteReason() {
        World world = new World(true);
        // remove the floor ahead so the moving player cannot come to a supported rest
        for (int x = 1; x <= 6; x++) for (int z = -12; z <= 12; z++) {
            world.blocks.remove(World.k(x, 63, z));
            world.surfaces.remove(World.k(x, 63, z));
        }
        world.bump();
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "floor removed", null, 0);
        var out = s.tick(2, moving(world, 0.5, F, 0.5, 0.4), ports);
        assertEquals(RecoveryState.FAILED, s.state(), out.detail());
        assertEquals(ReplanFailureReason.NO_SAFE_BRAKING_ROUTE, s.failure());
    }

    @Test void manualTakeoverStopsRecovery() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.PLANNING, s.state());
        var real = rest(world, 0.5, F, 0.5);
        var takeover = new RecoverySession.RealState(real.player(), 0, -0.0784, 0, 0f, true, "world-A", "overworld");
        var out = s.tick(3, takeover, ports);
        assertEquals(RecoveryState.FAILED, s.state());
        assertEquals(ReplanFailureReason.MANUAL_TAKEOVER, s.failure());
        assertTrue(out.releaseInput());
        assertTrue(ports.plans.get(0).cancelled, "pending plan must be cancelled on takeover");
    }

    @Test void lateResultFromOldGenerationIsDiscarded() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.planDelay = 3;
        RecoverySession s = session(world, ports);
        s.invalidate(1, "first", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports); // plan gen 1 starts
        long gen1 = s.generation();
        // a second invalidation arrives while planning; it must not start a parallel recovery
        // but the generation must advance so the first plan cannot publish
        s.invalidate(3, "second", null, 0);
        assertEquals(gen1 + 1, s.generation());
        ports.advancePlans(); // old plan completes late
        // the session is INVALIDATED (not PLANNING); a new tick starts a fresh recovery
        var out = s.tick(4, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.PLANNING, s.state(), out.detail());
        assertEquals(2, s.attempts());
        assertTrue(ports.plans.get(0).cancelled || s.generation() > gen1);
    }

    @Test void snapshotChangeDuringPlanningRejectsResult() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.planDelay = 2;
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        ports.advancePlans(); // still 1 tick left
        // world changes while planning: surface of a path block changes
        world.setFloor(3, 0, SurfaceProperties.of(0.98));
        ports.advancePlans();
        var out = s.tick(3, rest(world, 0.5, F, 0.5), ports);
        assertNotEquals(RecoveryState.READY_TO_RESUME, s.state(),
                "a plan whose R_publish != R_start must not become ready");
        assertTrue(s.state() == RecoveryState.SNAPSHOT_REFRESH || s.state() == RecoveryState.PLANNING,
                "state=" + s.state() + " detail=" + out.detail());
    }

    @Test void worldChangeBeforeResumeRetriesAndResumes() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports); // snapshot + plan gen 1
        ports.advancePlans();
        var ready = s.tick(3, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.READY_TO_RESUME, ready.state(), ready.detail());
        // the world changes between READY_TO_RESUME and the final commit
        world.setFloor(3, 0, SurfaceProperties.of(0.98));
        var retry = s.tick(4, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.INVALIDATED, retry.state(), retry.detail());
        assertEquals(1, s.attempts());
        long t = 5;
        for (int i = 0; i < 12 && s.state() != RecoveryState.RUNNING; i++) {
            s.tick(t++, rest(world, 0.5, F, 0.5), ports);
            ports.advancePlans();
            if (s.state() == RecoveryState.READY_TO_RESUME) s.tick(t++, rest(world, 0.5, F, 0.5), ports);
        }
        assertEquals(RecoveryState.RUNNING, s.state(), s.failureDetail());
        assertEquals(2, s.attempts());
        assertEquals(2, ports.plans.size());
    }

    @Test void retryExhaustionIsExplicit() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.forcePlanFail = true;
        ports.planDelay = 1;
        RecoverySession s = new RecoverySession(2, 0, 100000, 40);
        s.beginExecution(new Vector3(4.0, F, 0.5), 7, "world-A", "overworld");
        s.setMotion(P);
        s.invalidate(1, "changed", null, 0);
        long t = 2;
        for (int i = 0; i < 40 && s.state() != RecoveryState.FAILED; i++) {
            s.tick(t++, rest(world, 0.5, F, 0.5), ports);
            ports.advancePlans();
        }
        assertEquals(RecoveryState.FAILED, s.state(), s.failureDetail());
        assertEquals(ReplanFailureReason.REPLAN_RETRY_EXHAUSTED, s.failure());
        assertEquals(2, s.attempts());
    }

    @Test void unreliableVersionsFailExplicitly() {
        World world = new World(true);
        world.reliable = false;
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        var out = s.tick(2, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.FAILED, s.state());
        assertEquals(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, s.failure());
    }

    @Test void airborneInvalidationRequiresSafeLandingTrajectory() {
        World world = new World(true);
        Ports ports = new Ports(world);
        // build a jump action on the same world with a platform
        world.blocks.put(World.k(1, 64, 0), new io.geopath3d.geometry.BoxShape(AABB.of(1, 64, 0, 2, 65, 1)));
        world.surfaces.put(World.k(1, 64, 0), SurfaceProperties.defaultSurface());
        world.bump();
        var env = ports.localSnapshot(PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false));
        CollisionWorld cw = new CollisionWorld(env);
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false), P,
                new io.geopath3d.action.SnapshotMotionQuery(env), true);
        Action jump = new ActionGenerator(profile, cw).generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        assertNotNull(jump);
        RecoverySession s = session(world, ports);
        // invalidate while airborne at sample 4
        s.invalidate(1, "changed in flight", jump, 4);
        var mid = jump.trajectory().samples().get(4);
        var real = new RecoverySession.RealState(
                PlayerState.ofMinecraftFeet(mid.position().x(), mid.position().y(), mid.position().z(),
                        0.6, 1.8, false, false, false, false, false, false),
                mid.velocity().x(), mid.velocity().y(), mid.velocity().z(), 0f, false, "world-A", "overworld");
        var out = s.tick(2, real, ports);
        // the landing trajectory is still safe: recovery continues along the validated arc
        assertEquals(RecoveryState.AIRBORNE_RECOVERY, s.state(), out.detail());
        assertFalse(out.releaseInput(), "the safe landing continuation issues the recorded controls");
    }

    @Test void airborneInvalidationRejectsWhenLandingSupportRemoved() {
        World world = new World(true);
        Ports ports = new Ports(world);
        world.blocks.put(World.k(1, 64, 0), new io.geopath3d.geometry.BoxShape(AABB.of(1, 64, 0, 2, 65, 1)));
        world.surfaces.put(World.k(1, 64, 0), SurfaceProperties.defaultSurface());
        world.bump();
        var env = ports.localSnapshot(PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false));
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false), P,
                new io.geopath3d.action.SnapshotMotionQuery(env), true);
        Action jump = new ActionGenerator(profile, new CollisionWorld(env))
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F + 1, 0.5), true).action();
        assertNotNull(jump);
        // the platform is removed before the recovery check
        world.blocks.remove(World.k(1, 64, 0));
        world.surfaces.remove(World.k(1, 64, 0));
        world.bump();
        RecoverySession s = session(world, ports);
        // Directly assert the original landing trajectory is rejected (alternate steering disabled)
        s.setAllowAlternateLanding(false);
        s.invalidate(1, "platform removed", jump, 4);
        var mid = jump.trajectory().samples().get(4);
        var real = new RecoverySession.RealState(
                PlayerState.ofMinecraftFeet(mid.position().x(), mid.position().y(), mid.position().z(),
                        0.6, 1.8, false, false, false, false, false, false),
                mid.velocity().x(), mid.velocity().y(), mid.velocity().z(), 0f, false, "world-A", "overworld");
        var out = s.tick(2, real, ports);
        assertEquals(RecoveryState.FAILED, s.state(), out.detail());
        assertEquals(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, s.failure());
        assertTrue(out.releaseInput());
    }

    @Test void worldSwitchDuringRecoveryFailsWithoutInput() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        var real = rest(world, 0.5, F, 0.5);
        var switched = new RecoverySession.RealState(real.player(), 0, -0.0784, 0, 0f, false, "world-B", "overworld");
        var out = s.tick(3, switched, ports);
        assertEquals(RecoveryState.FAILED, s.state());
        assertTrue(out.releaseInput());
        assertTrue(ports.plans.get(0).cancelled);
    }

    @Test void playerMovedDuringPlanningBouncesToInvalidatedThenRecovers() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.planDelay = 5;
        RecoverySession s = session(world, ports);
        s.invalidate(1, "corridor changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.PLANNING, s.state());
        var moved = s.tick(3, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.INVALIDATED, s.state(),
                "a moving player during planning must re-evaluate, not fail: " + s.failureDetail());
        assertTrue(moved.releaseInput());
        assertTrue(ports.plans.get(0).cancelled, "the stale plan must be cancelled");
        // the player has stopped: recovery re-collects and re-plans from the real rest state
        long t = 10;
        for (int i = 0; i < 30 && s.state() != RecoveryState.RUNNING; i++) {
            s.tick(t++, rest(world, 0.5, F, 0.5), ports);
            ports.advancePlans();
            if (s.state() == RecoveryState.READY_TO_RESUME) s.tick(t++, rest(world, 0.5, F, 0.5), ports);
        }
        assertEquals(RecoveryState.RUNNING, s.state(), s.failureDetail());
        assertTrue(ports.plans.size() >= 2, "a new plan must be submitted after the bounce");
    }

    @Test void playerMovedWhileCollectingSnapshotBouncesToInvalidated() {
        World world = new World(true);
        Ports ports = new Ports(world);
        ports.snapshotSlices = 2;
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.SNAPSHOT_REFRESH, s.state());
        var moved = s.tick(3, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.INVALIDATED, s.state(),
                "a moving player when the snapshot completes must re-evaluate, not fail: " + s.failureDetail());
        assertTrue(moved.releaseInput());
    }

    @Test void playerMovedBeforeResumeBouncesToInvalidated() {
        World world = new World(true);
        Ports ports = new Ports(world);
        RecoverySession s = session(world, ports);
        s.invalidate(1, "changed", null, 0);
        s.tick(2, rest(world, 0.5, F, 0.5), ports);
        s.tick(3, rest(world, 0.5, F, 0.5), ports);
        ports.advancePlans();
        var ready = s.tick(4, rest(world, 0.5, F, 0.5), ports);
        assertEquals(RecoveryState.READY_TO_RESUME, ready.state(), ready.detail());
        var moved = s.tick(5, moving(world, 0.5, F, 0.5, 0.15), ports);
        assertEquals(RecoveryState.INVALIDATED, s.state(),
                "a moving player before resume must re-evaluate, not fail: " + s.failureDetail());
        assertTrue(moved.releaseInput());
    }
}
