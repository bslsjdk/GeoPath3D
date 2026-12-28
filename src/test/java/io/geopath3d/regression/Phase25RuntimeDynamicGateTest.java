package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.*;
import io.geopath3d.path.Path;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 red tests: runtime recovery must treat dynamic entities as first-class invalidation
 * sources. A dynamic risk inside the remaining recovery envelope must
 *  - bump generation,
 *  - release the old trajectory input immediately,
 *  - never keep executing the old brake/airborne controls;
 * a STALE dynamic revision must do the same. Both gates live in RecoverySession.checkEnvelope
 * and therefore run for BRAKING and AIRBORNE_RECOVERY.
 */
class Phase25RuntimeDynamicGateTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static final class World implements WorldStateSource {
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && Math.abs(x) <= 16 && Math.abs(z) <= 16)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
            return null;
        }
        @Override public io.geopath3d.environment.SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            return io.geopath3d.environment.SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return 1; }
        @Override public long chunkVersion(int x, int z) { return 1; }
        @Override public long chunkLifecycleVersion(int x, int z) { return 1; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static final class Ports implements RecoverySession.Ports {
        final World w;
        final AtomicBoolean risk = new AtomicBoolean(false);
        final AtomicLong dynRev = new AtomicLong(DynamicRevision.current());
        boolean revisionSupported = true;
        Ports(World w) { this.w = w; }
        @Override public RecoverySession.SnapshotSession startSnapshot(int a, int b, int c, int d, int e, int f) {
            Snap s = new Snap(w, a, b, c, d, e, f);
            return s;
        }
        @Override public RecoverySession.SnapshotSession startLocalSnapshot(int a, int b, int c, int d, int e, int f) {
            return startSnapshot(a, b, c, d, e, f);
        }
        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            return new RecoverySession.PlanHandle() {
                @Override public boolean done() { return false; }
                @Override public boolean usable() { return false; }
                @Override public Path path() { return null; }
                @Override public String note() { return ""; }
                @Override public RegionVersion version() { return null; }
                @Override public long revision() { return 0; }
                @Override public void cancel() { }
            };
        }
        @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
            return RegionVersion.capture(w, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        @Override public RegionVersion liveVersionForChunks(java.util.Set<ChunkKey> chunks) {
            return RegionVersion.captureForChunks(w, "world-A", "overworld", chunks);
        }
        @Override public Long currentDynamicRevision() {
            return revisionSupported ? dynRev.get() : null;
        }
        @Override public boolean dynamicRiskInEnvelope(long nowTick, List<AABB> remaining) { return risk.get(); }
    }

    private static final class Snap implements RecoverySession.SnapshotSession {
        final IncrementalSnapshotCollector c;
        Snap(World w, int a, int b, int c0, int d, int e, int f) {
            c = new IncrementalSnapshotCollector(w, "world-A", "overworld", a, b, c0, d, e, f, 100000);
        }
        @Override public boolean collectSlice(int blocks) { return c.collectSlice(100000); }
        @Override public boolean isComplete() { return c.isComplete(); }
        @Override public String inconsistency() { return c.inconsistency(); }
        @Override public EnvironmentSnapshot snapshot() { return c.build().snapshot(); }
        @Override public ChunkCoverage coverage() { return c.build().coverage(); }
        @Override public RegionVersion completedVersion() { return c.completedVersion(); }
        @Override public long contentRevision() { return c.contentRevision(); }
        @Override public void cancel() { c.cancel(); }
        @Override public int minX() { return -10; } @Override public int minY() { return -64; }
        @Override public int minZ() { return -10; } @Override public int maxX() { return 10; }
        @Override public int maxY() { return 80; } @Override public int maxZ() { return 10; }
    }

    private static RecoverySession.RealState grounded(double x, double vx) {
        return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(x, F, 0.5, 0.6, 1.8, true,
                false, false, false, false, false), vx, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession enterBraking(World w, Ports ports) {
        RecoverySession s = new RecoverySession(3, 0, 100000, 40);
        s.setLocalBlocksPerSlice(512);
        s.beginExecution(new Vector3(4.0, F, 0.5), 1, "world-A", "overworld");
        s.setMotion(P);
        s.invalidate(1, "change", null, 0);
        long t = 2;
        while (s.state() != RecoveryState.BRAKING && s.state() != RecoveryState.FAILED && t < 30) {
            s.tick(t++, grounded(0.5, 0.14), ports);
        }
        assertEquals(RecoveryState.BRAKING, s.state(), s.failureDetail());
        return s;
    }

    @Test void brakingDynamicRiskInvalidatesOldTrajectory() {
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports);
        long gen = s.generation();
        ports.risk.set(true);
        var out = s.tick(50, grounded(0.55, 0.12), ports);
        assertTrue(out.releaseInput(), "dynamic risk must release old trajectory input");
        assertTrue(s.generation() > gen, "generation must bump on dynamic risk");
        // after invalidation the session must not be in BRAKING with old plan (state INVALIDATED)
        assertEquals(RecoveryState.INVALIDATED, s.state(), "risk must return to INVALIDATED: " + out.detail());
    }

    @Test void staleDynamicRevisionInvalidatesOldTrajectory() {
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports);
        long gen = s.generation();
        DynamicRevision.bump(); // adapter observed new entity state but session saw older revision
        var out = s.tick(50, grounded(0.55, 0.12), ports);
        assertTrue(out.releaseInput());
        assertTrue(s.generation() > gen);
        assertEquals(RecoveryState.INVALIDATED, s.state(), out.detail());
    }

    @Test void noDynamicRiskKeepsBraking() {
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports);
        long gen = s.generation();
        var out = s.tick(50, grounded(0.55, 0.12), ports);
        assertEquals(gen, s.generation(), "no risk must not bump generation");
        assertEquals(RecoveryState.BRAKING, s.state(), out.detail());
    }

    @Test void dynamicRiskStillInvalidatesWhenRevisionUnsupported() {
        // PHASE-44 red test: Ports.dynamicRiskInEnvelope is an independent safety callback.
        // currentDynamicRevision() == null only means stale-revision tracking is unsupported;
        // it must not skip the risk callback entirely when the adapter reports an entity in the
        // remaining recovery envelope.
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports);
        long gen = s.generation();
        ports.revisionSupported = false;
        ports.risk.set(true);
        var out = s.tick(50, grounded(0.55, 0.12), ports);
        assertTrue(out.releaseInput(), "dynamic risk must release old trajectory input");
        assertTrue(s.generation() > gen, "generation must bump on dynamic risk");
        assertEquals(RecoveryState.INVALIDATED, s.state(), out.detail());
    }

    @Test void invalidationOutputCarriesCurrentGenerationAndRequestId() {
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports); // beginExecution requestId = 1
        long gen = s.generation();
        PlayerState airborne = PlayerState.ofMinecraftFeet(0.55, F + 0.5, 0.5, 0.6, 1.8,
                false, false, false, false, false, false);
        var air = new RecoverySession.RealState(airborne, 0, 0, 0, 0f, false, "world-A", "overworld");
        var out = s.tick(50, air, ports);
        assertEquals(RecoveryState.INVALIDATED, out.state(), out.detail());
        assertTrue(s.generation() > gen);
        assertEquals(s.generation(), out.generation(),
                "Output.generation must match the session generation, not 0");
        assertEquals(1L, out.requestId(),
                "Output.requestId must match beginExecution requestId, not 0");
    }
}
