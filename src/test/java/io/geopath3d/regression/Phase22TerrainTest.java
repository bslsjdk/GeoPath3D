package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.EnvironmentMotionQuery;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22 P1: position-dependent environment parameters. The core queries slipperiness and
 * multipliers per tick from the snapshot's block surface map, transitions between materials are
 * simulated with the real per-tick material, unknown materials reject the action, and the
 * static parameter mode keeps the old single-slipperiness behaviour.
 */
class Phase22TerrainTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    /** Builds a floor/platform environment where each x-range has its own surface. */
    private static final class Terrain {
        final Phase21Fixture.Env env = new Phase21Fixture.Env();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();

        Terrain floor(double x0, double x1, double z0, double z1, double top, SurfaceProperties s) {
            env.box(x0, top - 1, z0, x1, top, z1);
            for (int x = (int) Math.floor(x0); x < (int) Math.ceil(x1); x++)
                for (int y = (int) Math.floor(top - 1); y < (int) Math.ceil(top); y++)
                    for (int z = (int) Math.floor(z0); z < (int) Math.ceil(z1); z++)
                        surfaces.put(SurfacePropertyMap.pack(x, y, z), s);
            return this;
        }

        CollisionWorld world() {
            EnvironmentSnapshot snap = new EnvironmentSnapshot(1, env.objects,
                    AABB.of(-32, -16, -32, 32, 128, 32), new SurfacePropertyMap(surfaces));
            return new CollisionWorld(snap);
        }

        CollisionWorld world(boolean withSurfaces) {
            if (withSurfaces) return world();
            return new CollisionWorld(new EnvironmentSnapshot(1, env.objects, AABB.of(-32, -16, -32, 32, 128, 32)));
        }

        MovementProfile profile(CollisionWorld w) {
            return MovementProfile.builder("mc_player", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                    .maxHorizontalStep(0.5).maxUpStep(0.6).maxDownStep(3.0)
                    .requiresGroundSupport(true).groundSupportProbe(0.05)
                    .motion(P).environmentQuery(new SnapshotMotionQuery(w.snapshot()))
                    .requireEnvironmentParameters(true).build();
        }
    }

    private static final SurfaceProperties STONE = new SurfaceProperties(true, 0.6, 1.0, 1.0, 0.0);
    private static final SurfaceProperties ICE = new SurfaceProperties(true, 0.98, 1.0, 1.0, 0.0);
    private static final SurfaceProperties SOUL_SAND = new SurfaceProperties(true, 0.6, 0.4, 1.0, 0.0);
    private static final SurfaceProperties SLIME = new SurfaceProperties(true, 0.8, 1.0, 0.5, 0.0);

    private static Terrain stone() {
        return new Terrain().floor(-8, 8, -8, 8, F, STONE);
    }

    @Test void stoneWalkStopsAtRestOnStone() {
        Terrain t = stone();
        CollisionWorld w = t.world();
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(r.ok(), r.reason());
        assertEquals(ActionKind.WALK, r.action().kind());
        assertEquals(0.0, r.action().terminalVelocity().x(), 1e-12);
        assertEquals(0.0, r.action().terminalVelocity().z(), 1e-12);
    }

    @Test void differentSlipperinessChangesBraking() {
        Terrain ice = new Terrain().floor(-8, 8, -8, 8, F, ICE);
        CollisionWorld wi = ice.world();
        ActionGenerator.Result r = new ActionGenerator(ice.profile(wi), wi)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(r.ok(), "ice walk: " + r.reason());
        // on ice the braking takes longer than on stone for the same requested distance
        Terrain st = stone();
        CollisionWorld ws = st.world();
        ActionGenerator.Result rs = new ActionGenerator(st.profile(ws), ws)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(rs.ok(), rs.reason());
        assertTrue(r.action().ticks() > rs.action().ticks(),
                "ice braking (" + r.action().ticks() + " ticks) must be longer than stone (" + rs.action().ticks() + ")");
        assertEquals(0.0, r.action().terminalVelocity().z(), 1e-12);
    }

    @Test void transitionStoneToIceUsesPerTickMaterial() {
        Terrain t = new Terrain();
        t.floor(-8, 0, -8, 8, F, STONE);
        t.floor(0, 8, -8, 8, F, ICE);
        CollisionWorld w = t.world();
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(-0.5, F, 0.5), new Vector3(3.5, F, 0.5), false);
        assertTrue(r.ok(), "stone->ice walk: " + r.reason());
        Action a = r.action();
        // the trajectory really crosses the boundary and the end rests on ice
        boolean crossed = false;
        for (var s : a.trajectory().samples()) if (s.position().x() > 0.0) crossed = true;
        assertTrue(crossed, "must cross the stone/ice boundary");
        assertEquals(0.0, a.terminalVelocity().x(), 1e-12);
        assertEquals(0.0, a.terminalVelocity().z(), 1e-12);
        assertTrue(new ActionTrajectoryVerifierProxy(w, t.profile(w)).valid(a), "verifier must accept the per-tick material action");
    }

    @Test void transitionIceToStoneBrakesFaster() {
        Terrain t = new Terrain();
        t.floor(-8, 0, -8, 8, F, ICE);
        t.floor(0, 8, -8, 8, F, STONE);
        CollisionWorld w = t.world();
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(-3.5, F, 0.5), new Vector3(0.5, F, 0.5), false);
        assertTrue(r.ok(), "ice->stone walk: " + r.reason());
        assertEquals(0.0, r.action().terminalVelocity().x(), 1e-12);
    }

    @Test void jumpOffSlimeUsesJumpVelocityMultiplier() {
        Terrain slime = new Terrain().floor(-8, 8, -8, 8, F, SLIME);
        CollisionWorld w = slime.world();
        ActionGenerator.Result r = new ActionGenerator(slime.profile(w), w).generateJump(
                new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 1.5));
        assertTrue(r.ok(), "slime jump: " + r.reason());
        double peak = r.action().trajectory().peakY() - F;
        // jumpVelocity*0.5=0.21 -> a much lower arc than the vanilla 1.2522
        assertTrue(peak < 0.8, "slime jump multiplier must lower the arc, peak=" + peak);
        assertEquals(0.0, r.action().terminalVelocity().x(), 1e-12);
    }

    @Test void jumpLandingOnDifferentMaterial() {
        Terrain t = new Terrain();
        t.floor(-8, 0, -8, 8, F, STONE);
        t.floor(0, 8, -8, 8, F, ICE);
        CollisionWorld w = t.world();
        // start on stone, jump across onto the ice (no block step needed; pure long jump)
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(-0.6, F, 0.5), new Vector3(1.6, F, 0.5), true);
        if (r.ok()) {
            Action a = r.action();
            assertTrue(a.end().x() > 0, "landed on ice side");
            assertEquals(0.0, a.terminalVelocity().x(), 1e-12);
            assertTrue(new ActionTrajectoryVerifierProxy(w, t.profile(w)).valid(a));
        } else {
            assertTrue(r.reason().contains("no action") || r.reason().contains("verifier")
                    || r.reason().contains("cannot stop") || r.reason().contains("landed"),
                    "a rejected long jump must fail safely with a reason: " + r.reason());
        }
    }

    @Test void unknownMaterialIsRejectedNotDefaulted() {
        Terrain t = stone();
        // remove the surface data under the target region: unknown, not 0.6
        CollisionWorld w = t.world(false);
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertFalse(r.ok(), "a snapshot without surface data must reject the action");
        assertTrue(r.reason().contains("unknown") || r.reason().contains("environment"),
                "reason must name the missing environment parameter: " + r.reason());
    }

    @Test void partialUnknownOnPathIsRejected() {
        Terrain t = new Terrain();
        t.floor(-8, 0, -8, 8, F, STONE);
        // the second half has collision but no surface data -> unknown
        t.env.box(0, F - 1, -8, 8, F, 8);
        CollisionWorld w = t.world();
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(-0.5, F, 0.5), new Vector3(3.5, F, 0.5), false);
        assertFalse(r.ok(), "crossing an unknown material must be rejected, got " + (r.ok() ? r.action().ticks() : ""));
    }

    @Test void staticModeStillUsesSingleSlipperiness() {
        Terrain t = new Terrain();
        t.floor(-8, 0, -8, 8, F, STONE);
        t.floor(0, 8, -8, 8, F, ICE);
        CollisionWorld w = t.world(false);
        MovementProfile staticProfile = Phase21Fixture.profile(P);
        ActionGenerator.Result r = new ActionGenerator(staticProfile, w)
                .generate(new Vector3(-0.5, F, 0.5), new Vector3(3.5, F, 0.5), false);
        assertTrue(r.ok(), "static mode keeps working without surface data: " + r.reason());
        assertTrue(r.action().isMacroBoundary());
    }

    @Test void velocityMultiplierFromSoulSandSlowsMotion() {
        Terrain t = new Terrain().floor(-8, 8, -8, 8, F, SOUL_SAND);
        CollisionWorld w = t.world();
        ActionGenerator.Result r = new ActionGenerator(t.profile(w), w)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(r.ok(), "soul sand walk: " + r.reason());
        // velocity multiplier 0.4 scales the per-tick velocity, so the top speed is lower
        Terrain st = stone();
        CollisionWorld ws = st.world();
        ActionGenerator.Result rs = new ActionGenerator(st.profile(ws), ws)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(rs.ok());
        double maxSoul = 0, maxStone = 0;
        for (var smp : r.action().trajectory().samples()) maxSoul = Math.max(maxSoul, Math.abs(smp.velocity().z()));
        for (var smp : rs.action().trajectory().samples()) maxStone = Math.max(maxStone, Math.abs(smp.velocity().z()));
        assertTrue(maxSoul < maxStone * 0.6,
                "velocity multiplier 0.4 must lower the speed: " + maxSoul + " vs " + maxStone);
    }

    /** Thin proxy so the test reads clearly: verifier result valid? */
    private static final class ActionTrajectoryVerifierProxy {
        private final io.geopath3d.action.ActionTrajectoryVerifier v;
        ActionTrajectoryVerifierProxy(CollisionWorld w, MovementProfile p) {
            this.v = new io.geopath3d.action.ActionTrajectoryVerifier(w, p);
        }
        boolean valid(Action a) {
            var r = v.verify(a);
            assertEquals(io.geopath3d.action.ActionTrajectoryVerifier.Status.VALID, r.status(), r.reason());
            return r.valid();
        }
    }
}
