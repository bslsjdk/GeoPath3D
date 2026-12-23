package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;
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
 * PHASE-23 audit reproductions: these tests describe the required safe behaviour and must
 * FAIL on the Phase-22 code before the fix. They are the red baseline for the recovery work.
 */
class Phase23ReproTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class FakeWorld implements WorldStateSource {
        final Map<Long, io.geopath3d.geometry.Shape3D> blocks = new java.util.concurrent.ConcurrentHashMap<>();
        long env = 1;
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        FakeWorld(Phase21Fixture.Env env) {
            for (var o : env.objects) {
                var b = o.worldBounds();
                for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                    for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                        blocks.put(k(x, (int) Math.floor(b.minY()), z), new io.geopath3d.geometry.BoxShape(
                                AABB.of(b.minX(), b.minY(), b.minZ(), b.maxX(), b.maxY(), b.maxZ())));
            }
        }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return env; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static Path walkPath(Phase21Fixture.Env env) {
        CollisionWorld w = env.world();
        Action a = new ActionGenerator(PROFILE, w).generate(new Vector3(0.5, F, 0.5), new Vector3(2.5, F, 0.5), false).action();
        assertNotNull(a);
        List<PathSegment> segs = List.of(PathSegment.ofAction(a));
        Path p = Path.ofWithSegments(List.of(a.start(), a.end()), segs, PROFILE, 1);
        var vr = new PathValidator(w).validate(p);
        assertTrue(vr.valid(), vr.failures().toString());
        return p.withValidation(vr);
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

    private static NavigationExecutionController.Input input(FakeWorld w, double x, double y, double z,
                                                            boolean onGround, double vx, double vy, double vz) {
        PlayerState ps = PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, onGround, false, false, false, false, false);
        return new NavigationExecutionController.Input(ps, "world-A", "overworld",
                RegionVersion.capture(w, "world-A", "overworld", -32, -32, 31, 31),
                false, true, true, false, System.nanoTime(), null, true, null, vx, vy, vz);
    }

    /** P0-1: a moving player must never be treated as a rest start and executed as RUNNING. */
    @Test void startWhileMovingMustNotRun() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        FakeWorld fw = new FakeWorld(env);
        Path p = walkPath(env);
        NavigationExecutionController c = new NavigationExecutionController();
        c.start(handle(fw, p));
        // player is still sliding at 0.15 blocks/tick when the action begins
        var out = c.tick(input(fw, 0.5, F, 0.5, true, 0.15, 0.0, 0.0));
        assertNotEquals(NavigationExecutionController.State.RUNNING, c.state(),
                "a moving player must not be accepted as a rest start");
        assertTrue(out.releaseInput(), "no input may be issued to a moving start");
    }

    /** P0-2: braking from a moving grounded state must be a validated zero-input trajectory. */
    @Test void brakePlanStopsAtRealRest() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        EnvironmentSnapshot snap = knownSurfaceSnapshot(env);
        var r = BrakePlanner.plan(snap, P, PROFILE, new Vector3(0.5, F, 0.5),
                new Vector3(0.15, -0.0784000015258789, 0.0), true, 0f,
                coverageOf(env), 40);
        assertTrue(r.ok(), "safe braking on open flat ground must exist: " + r.reason() + " " + r.detail());
        var last = r.plan().finalState();
        assertTrue(last.onGround(), "brake must end on the ground");
        assertTrue(Math.abs(last.velocity().x()) < 0.003 && Math.abs(last.velocity().z()) < 0.003,
                "brake must end at real rest, v=" + last.velocity());
        assertEquals(0, r.plan().samples().get(0).control().forward(), 1e-9);
    }

    @Test void brakePlanRejectsWhenSpaceIsInsufficient() {
        // floor ends just ahead: the coasting player leaves the ledge and cannot come to a
        // supported rest, so no safe braking trajectory exists
        Phase21Fixture.Env env = new Phase21Fixture.Env().box(-8, F - 1, -8, 8, F, 1.0);
        EnvironmentSnapshot snap = knownSurfaceSnapshot(env);
        var r = BrakePlanner.plan(snap, P, PROFILE, new Vector3(0.5, F, 0.5),
                new Vector3(0.0, -0.0784000015258789, 0.55), true, 0f,
                coverageOf(env), 40);
        assertFalse(r.ok(), "coasting off a ledge must be rejected as unsafe braking");
        assertTrue(r.reason() == ReplanFailureReason.NO_SAFE_BRAKING_ROUTE
                        || r.reason() == ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES,
                "must reject with a concrete braking/surface reason, was " + r.reason());
    }

    @Test void brakePlanRejectsUnknownSurface() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        // snapshot without surface properties: all materials unknown
        EnvironmentSnapshot snap = env.world().snapshot();
        var r = BrakePlanner.plan(snap, P, PROFILE, new Vector3(0.5, F, 0.5),
                new Vector3(0.1, -0.0784000015258789, 0.0), true, 0f,
                coverageOf(env), 40);
        assertFalse(r.ok(), "unknown material must not be assumed");
        assertEquals(ReplanFailureReason.UNKNOWN_SURFACE_PROPERTIES, r.reason());
    }

    /** Snapshot with known default surface properties for every floor block under the area. */
    private static EnvironmentSnapshot knownSurfaceSnapshot(Phase21Fixture.Env env) {
        java.util.Map<Long, io.geopath3d.environment.SurfaceProperties> map = new java.util.LinkedHashMap<>();
        for (var o : env.objects) {
            var b = o.worldBounds();
            for (int x = (int) Math.floor(b.minX()); x <= (int) Math.floor(b.maxX()); x++)
                for (int y = (int) Math.floor(b.minY()); y <= (int) Math.floor(b.maxY()); y++)
                    for (int z = (int) Math.floor(b.minZ()); z <= (int) Math.floor(b.maxZ()); z++)
                        map.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, y, z),
                                io.geopath3d.environment.SurfaceProperties.defaultSurface());
        }
        return new EnvironmentSnapshot(1, env.objects, AABB.of(-32, -16, -32, 32, 128, 32),
                new io.geopath3d.environment.SurfacePropertyMap(map));
    }

    private static ChunkCoverage coverageOf(Phase21Fixture.Env env) {
        return new ChunkCoverage(-32, 31, -32, 31, 0, 100,
                Map.of(new ChunkKey(0, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, 0), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(0, -1), WorldStateSource.ChunkState.LOADED,
                        new ChunkKey(-1, -1), WorldStateSource.ChunkState.LOADED));
    }

    /** P0-4: airborne state must be recovered only through a still-safe landing trajectory. */
    @Test void airborneRecoveryRequiresSafeLandingTrajectory() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        CollisionWorld w = env.world();
        Action jump = new ActionGenerator(PROFILE, w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        assertNotNull(jump);
        assertEquals(ActionKind.JUMP, jump.kind());
        // mid-flight state from the trajectory
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State state = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        EnvironmentSnapshot snap = knownSurfaceSnapshot(env);
        var r = AirborneRecovery.check(snap, PROFILE, jump, 4, state, coverageOf(env),
                new SupportModel(new CollisionWorld(snap), io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING));
        assertTrue(r.safe(), "the validated landing trajectory is still safe in the unchanged world: " + r.detail());
        assertFalse(r.continuation().isEmpty());
    }

    @Test void airborneRecoveryRejectsWhenLandingSupportRemoved() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        CollisionWorld w = env.world();
        Action jump = new ActionGenerator(PROFILE, w).generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F + 1.0, 1.5), true).action();
        var mid = jump.trajectory().samples().get(4);
        JumpDynamics.State state = new JumpDynamics.State(mid.position(), mid.velocity(), mid.onGround(), 0f, false);
        // new snapshot: the platform is gone
        Phase21Fixture.Env changed = new Phase21Fixture.Env().floor();
        EnvironmentSnapshot snap = knownSurfaceSnapshot(changed);
        var r = AirborneRecovery.check(snap, PROFILE, jump, 4, state, coverageOf(env),
                new SupportModel(new CollisionWorld(snap), io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING));
        assertFalse(r.safe(), "landing support is gone; must not invent a safe landing");
        assertEquals(ReplanFailureReason.AIRBORNE_RECOVERY_UNSAFE, r.reason());
    }

    /** P0-3: generation must reject a late result from an older generation. */
    @Test void oldGenerationResultIsRejected() {
        ReplanTransaction tx = new ReplanTransaction();
        long g1 = tx.begin();
        long g2 = tx.begin();
        assertTrue(tx.isCurrent(g2));
        assertFalse(tx.isCurrent(g1));
        assertFalse(tx.isCurrent(g2 + 1));
    }

    @Test void staleStartVersionIsRejectedAtPublish() {
        ReplanTransaction tx = new ReplanTransaction();
        FakeWorld w = new FakeWorld(new Phase21Fixture.Env().floor());
        RegionVersion start = RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15);
        long g = tx.begin();
        var token = tx.start(g, start, List.copyOf(start.chunks().keySet()));
        w.env++;
        RegionVersion live = RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15);
        var pr = tx.verifyPublish(token, live);
        assertFalse(pr.accepted(), "region changed during planning must reject the result");
        assertEquals(ReplanFailureReason.SNAPSHOT_CHANGED_DURING_PLANNING, pr.failure());
    }

    @Test void invalidatedGenerationRejectsPublish() {
        ReplanTransaction tx = new ReplanTransaction();
        FakeWorld w = new FakeWorld(new Phase21Fixture.Env().floor());
        RegionVersion v = RegionVersion.capture(w, "world-A", "overworld", 0, 0, 15, 15);
        long g = tx.begin();
        var token = tx.start(g, v, List.copyOf(v.chunks().keySet()));
        tx.invalidate();
        var pr = tx.verifyPublish(token, v);
        assertFalse(pr.accepted(), "invalidated generation must not publish");
    }

    @Test void retryPolicyIsBoundedAndCoalesces() {
        ReplanRetryPolicy p = new ReplanRetryPolicy(2, 5);
        p.onInvalidation(0, 10);
        assertFalse(p.ready(3), "must wait for the coalescing window");
        assertTrue(p.ready(5));
        p.attemptStarted(5);
        p.onInvalidation(6, 11);
        p.onInvalidation(7, 12); // merged into the pending window
        assertTrue(p.ready(12));
        p.attemptStarted(12);
        p.onInvalidation(13, 13);
        assertTrue(p.exhausted());
        assertFalse(p.ready(20), "exhausted policy never retries again");
        assertEquals(2, p.attempts());
    }

    @Test void stateMachineRejectsIllegalTransitions() {
        ReplanStateMachine m = new ReplanStateMachine();
        assertEquals(RecoveryState.RUNNING, m.state());
        assertTrue(m.transition(RecoveryState.INVALIDATED));
        assertTrue(m.transition(RecoveryState.BRAKING));
        assertFalse(m.transition(RecoveryState.PLANNING), "BRAKING -> PLANNING is not allowed");
        assertEquals(RecoveryState.BRAKING, m.state());
        assertTrue(m.transition(RecoveryState.SNAPSHOT_REFRESH));
        assertTrue(m.transition(RecoveryState.PLANNING));
        assertTrue(m.transition(RecoveryState.READY_TO_RESUME));
        assertTrue(m.transition(RecoveryState.RUNNING));
    }
}
