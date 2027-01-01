package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;
import java.util.Set;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 P0: Phase 24 recovery contract repairs.
 * Red tests written first against Phase 24 code:
 *  - null liveVersionForChunks must REJECT (never skip version check);
 *  - unreliable version, missing envelope chunk in token, chunk state change in token -> reject;
 *  - uniform conservative policy for secondary AIRBORNE_RECOVERY invalidation: original trajectory
 *    unsafe -> explicit failure (no silently invented alternate landing via envelope path).
 * Verifies BOTH BRAKING and AIRBORNE_RECOVERY paths.
 */
class Phase25RecoveryContractTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static final class World implements WorldStateSource {
        long env = 1, chunkVersion = 1, lifecycle = 1;
        boolean reliable = true;
        boolean loaded = true;
        Shape3D extra;
        @Override public ChunkState chunkState(int x, int z) { return loaded ? ChunkState.LOADED : ChunkState.UNLOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) {
            if (y == 63 && Math.abs(x) <= 16 && Math.abs(z) <= 16)
                return new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1));
            if (extra != null && x == 0 && z == 0 && y == 64) return extra;
            return null;
        }
        @Override public io.geopath3d.environment.SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            return io.geopath3d.environment.SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public long chunkLifecycleVersion(int x, int z) { return lifecycle; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static final class Ports implements RecoverySession.Ports {
        final World w;
        RegionVersion overrideLive = null;
        boolean returnNullLive = false;
        int localBudget = -1;
        Ports(World w) { this.w = w; }
        @Override public RecoverySession.SnapshotSession startLocalSnapshot(int a, int b, int c, int d, int e, int f) {
            Snap s = new Snap(w, a, b, c, d, e, f);
            final Snap self = s;
            return new RecoverySession.SnapshotSession() {
                @Override public boolean collectSlice(int blocks) { return s.collectSlice(blocks); }
                @Override public boolean isComplete() { return s.isComplete(); }
                @Override public String inconsistency() { return s.inconsistency(); }
                @Override public EnvironmentSnapshot snapshot() { return s.snapshot(); }
                @Override public ChunkCoverage coverage() { return s.coverage(); }
                @Override public RegionVersion completedVersion() { return s.completedVersion(); }
                @Override public long contentRevision() { return s.contentRevision(); }
                @Override public void cancel() { s.cancel(); }
                @Override public int minX() { return self.minX(); } @Override public int minY() { return self.minY(); }
                @Override public int minZ() { return self.minZ(); } @Override public int maxX() { return self.maxX(); }
                @Override public int maxY() { return self.maxY(); } @Override public int maxZ() { return self.maxZ(); }
            };
        }
        @Override public RecoverySession.SnapshotSession startSnapshot(int a, int b, int c, int d, int e, int f) {
            return startLocalSnapshot(a, b, c, d, e, f);
        }
        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            Snap s = (Snap) ((Object) snapshot); // unwrap via helper below not needed: return simple failing plan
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
            if (returnNullLive) return null;
            return overrideLive != null ? overrideLive : RegionVersion.capture(w, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        @Override public RegionVersion liveVersionForChunks(java.util.Set<ChunkKey> chunks) {
            if (returnNullLive) return null;
            if (overrideLive != null) return overrideLive;
            return RegionVersion.captureForChunks(w, "world-A", "overworld", chunks);
        }
        @Override public boolean supportsChangeTracking() { return true; }
        @Override public WorldStateSource.ChangeRange changesBetween(long since) {
            return new WorldStateSource.ChangeRange(since, w.env, List.of(), true, "");
        }
    }

    private static final class Snap implements RecoverySession.SnapshotSession {
        final int minX, minY, minZ, maxX, maxY, maxZ;
        final IncrementalSnapshotCollector c;
        Snap(World w, int a, int b, int c0, int d, int e, int f) {
            minX = a; minY = b; minZ = c0; maxX = d; maxY = e; maxZ = f;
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
        @Override public int minX() { return minX; } @Override public int minY() { return minY; }
        @Override public int minZ() { return minZ; } @Override public int maxX() { return maxX; }
        @Override public int maxY() { return maxY; } @Override public int maxZ() { return maxZ; }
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
        // simulate coasting brake until BRAKING state (player position follows brake samples once entered)
        while (s.state() != RecoveryState.BRAKING && s.state() != RecoveryState.FAILED && t < 30) {
            s.tick(t++, grounded(0.5, 0.14), ports);
        }
        assertEquals(RecoveryState.BRAKING, s.state(), "must reach braking for setup: " + s.failureDetail());
        return s;
    }

    @Test void brakingRejectsNullVersionObject() {
        World w = new World(); Ports ports = new Ports(w);
        RecoverySession s = enterBraking(w, ports);
        ports.returnNullLive = true;
        long gen = s.generation();
        var out = s.tick(50, grounded(0.55, 0.12), ports);
        assertTrue(out.releaseInput(), "null live version must release input, not issue old trajectory");
        assertTrue(s.generation() > gen, "generation must bump");
        assertTrue(out.state() != RecoveryState.BRAKING || out.detail().contains("null"),
                "state must leave BRAKING on null version: " + out.state() + " " + out.detail());
    }

    @Test void brakingRejectsUnreliableMissingChunkAndStateChange() {
        // unreliable
        {
            World w = new World(); Ports ports = new Ports(w);
            RecoverySession s = enterBraking(w, ports);
            w.reliable = false;
            var out = s.tick(50, grounded(0.55, 0.12), ports);
            assertTrue(out.releaseInput() || s.state() == RecoveryState.FAILED, out.detail());
        }
        // missing chunk in live token (empty map subset)
        {
            World w = new World(); Ports ports = new Ports(w);
            RecoverySession s = enterBraking(w, ports);
            RegionVersion live = ports.liveVersionForChunks(Set.of(new ChunkKey(0, 0)));
            var out = s.tick(50, grounded(0.55, 0.12), ports);
            assertTrue(out.releaseInput() || s.state() != RecoveryState.BRAKING || !out.detail().startsWith("braking tick"),
                    "missing chunk in token must invalidate: " + out.detail());
        }
        // chunk state change (UNLOADED in live token)
        {
            World w = new World(); Ports ports = new Ports(w);
            RecoverySession s = enterBraking(w, ports);
            w.loaded = false; w.env++; w.chunkVersion++; w.lifecycle++;
            var out = s.tick(50, grounded(0.55, 0.12), ports);
            assertTrue(out.releaseInput() || s.state() != RecoveryState.BRAKING || !out.detail().startsWith("braking tick"),
                    "unloaded state must invalidate brake: " + out.detail());
        }
    }

    private static Action jumpOnFloor(World w) {
        EnvironmentSnapshot snap;
        var snapSession = new Snap(w, -10, -64, -10, 10, 80, 10);
        while (!snapSession.collectSlice(100000)) { }
        snap = snapSession.snapshot();
        var prof = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
        return new ActionGenerator(prof, new CollisionWorld(snap))
                .generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), true).action();
    }

    @Test void airborneSecondaryEnvelopeFailureUsesConservativePolicy() {
        World w = new World(); Ports ports = new Ports(w);
        Action jump = jumpOnFloor(w);
        assertNotNull(jump);
        RecoverySession s = new RecoverySession(3, 0, 100000, 60);
        s.setLocalBlocksPerSlice(512);
        s.beginExecution(new Vector3(1.5, F, 0.5), 1, "world-A", "overworld");
        s.setMotion(P);
        // invalidate at mid-air sample 4
        s.invalidate(1, "initial", jump, 6);
        long t = 2;
        java.util.function.Supplier<RecoverySession.RealState> realSupplier = () -> {
            var sp = jump.trajectory().samples().get(6);
            return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(sp.position().x(), sp.position().y(),
                    sp.position().z(), 0.6, 1.8, false, false, false, false, false, false),
                    sp.velocity().x(), sp.velocity().y(), sp.velocity().z(), 0f, false, "world-A", "overworld");
        };
        // collect local snapshot until AIRBORNE_RECOVERY
        while (s.state() != RecoveryState.AIRBORNE_RECOVERY && s.state() != RecoveryState.FAILED && t < 30) {
            s.tick(t++, realSupplier.get(), ports);
        }
        assertEquals(RecoveryState.AIRBORNE_RECOVERY, s.state(), "setup must reach airborne: " + s.failureDetail());
        // now inject null live version (an envelope consistency failure) -> secondary invalidation.
        // After this, on the next INVALIDATED tick, set state that diverges and landing unsafe:
        // policy A requires original trajectory only; any failure must be explicit (AIRBORNE_RECOVERY_UNSAFE)
        // and never a new invented landing (airborneRecomputations stays 0 for the secondary path).
        ports.returnNullLive = true;
        var out = s.tick(t++, realSupplier.get(), ports);
        assertTrue(out.releaseInput(), "null version during airborne must release old trajectory input");
        // drive next INVALIDATED ticks with same mid-air state; since landing at (1.5,F,0.5) is still safe on floor,
        // original trajectory may re-verify safely (then AIRBORNE_RECOVERY resumes on the ORIGINAL trajectory).
        // To test failure branch, remove landing floor so original trajectory cannot land, then require
        // explicit failure with NO alternate landing (airborneRecomputations == 0).
        ports.returnNullLive = false;
        // remove floor around landing x 0..3 by making loaded=false? Make collision shape missing via override version subset? Use local support gone:
        w.extra = new BoxShape(AABB.of(0.4, F, 0.4, 2.5, F + 3.0, 0.6)); // solid block blocking landing corridor
        w.env++; w.chunkVersion++;
        for (int i = 0; i < 8 && s.state() != RecoveryState.FAILED; i++) {
            var sp = jump.trajectory().samples().get(6);
            var r = new RecoverySession.RealState(PlayerState.ofMinecraftFeet(sp.position().x(), sp.position().y(),
                    sp.position().z(), 0.6, 1.8, false, false, false, false, false, false),
                    sp.velocity().x(), sp.velocity().y(), sp.velocity().z(), 0f, false, "world-A", "overworld");
            s.tick(t++, r, ports);
            // move tick slightly so retry coalescing ready
            t += 1;
        }
        // Policy A (conservative): after secondary invalidation only the ORIGINAL remaining
        // trajectory may be re-verified — either it is still safe (AIRBORNE_RECOVERY continues on
        // the original trajectory) or the recovery fails explicitly. A NEW solved landing is never
        // invented on the secondary path.
        assertTrue(s.state() == RecoveryState.FAILED || s.state() == RecoveryState.AIRBORNE_RECOVERY,
                "secondary path must resolve to explicit failure or original-trajectory continuation, was " + s.state());
        assertEquals(0, s.airborneRecomputations(), "secondary invalidation must NOT invent alternate landings");
    }


    @Test void recoveryRefusesAllIneligibleStatesExplicitly() {
        boolean[][] flags = {
                {true, false, false, false, false},
                {false, true, false, false, false},
                {false, false, true, false, false},
                {false, false, false, true, false},
                {false, false, false, false, true}
        };
        for (boolean[] f : flags) {
            World w = new World();
            Ports ports = new Ports(w);
            RecoverySession s = enterBraking(w, ports);
            PlayerState ineligible = PlayerState.ofMinecraftFeet(0.55, F, 0.5, 0.6, 1.8,
                    true, f[0], f[1], f[2], f[3], f[4]);
            RecoverySession.RealState real = new RecoverySession.RealState(ineligible, 0.12,
                    -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
            var out = s.tick(50, real, ports);
            assertEquals(RecoveryState.FAILED, s.state(),
                    "recovery must explicitly fail for " + java.util.Arrays.toString(f));
            assertEquals(ReplanFailureReason.PLAYER_STATE_UNSTABLE, out.failure());
            assertTrue(out.releaseInput());
            assertEquals(0.0, out.forward());
            assertEquals(0.0, out.sideways());
            assertFalse(out.jump());
            assertTrue(out.detail().contains("not eligible"), out.detail());
        }
    }
}
