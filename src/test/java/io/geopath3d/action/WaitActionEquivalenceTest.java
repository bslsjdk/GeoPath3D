package io.geopath3d.action;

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
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * PHASE-38 step 4: {@code WaitAction.validTicks} (verifier-free fast path) must agree with the
 * materialising {@code buildPrefixes} acceptance rule on every position kind (supported,
 * blocked, unsupported), and {@code buildPrefix} must produce value-identical WAIT actions.
 */
class WaitActionEquivalenceTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot world() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -3; x <= 3; x++) for (int z = -3; z <= 3; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 68; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        // a wall block: (1,64,1)..(2,66,2)
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(1, 64, 1, 2, 66, 2)), Transform3D.IDENTITY));
        surf.put(SurfacePropertyMap.pack(1, 64, 1), SurfaceProperties.defaultSurface());
        // a slab: (0,64,1)..(1,64.5,2)
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(0, 64, 1, 1, 64.5, 2)), Transform3D.IDENTITY));
        surf.put(SurfacePropertyMap.pack(0, 64, 1), SurfaceProperties.defaultSurface());
        return new EnvironmentSnapshot(1, objs, AABB.of(-4, 62, -4, 5, 70, 5), new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap, boolean support) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), support);
    }

    private static String bits(double v) { return Long.toHexString(Double.doubleToLongBits(v)); }

    @Test
    void validTicksAgreesWithBuildPrefixesOnEveryPositionKind() {
        EnvironmentSnapshot snap = world();
        CollisionWorld cw = new CollisionWorld(snap);
        MovementProfile prof = profile(snap, true);
        Vector3[] positions = {
                new Vector3(0.5, F, 0.5),          // plain supported ground
                new Vector3(0.5, F, 1.5),          // next to the wall
                new Vector3(1.5, F, 1.5),          // inside the wall block
                new Vector3(0.5, F + 0.5, 1.5),    // on top of the slab (supported, 1.8 tall? body blocked by wall no)
                new Vector3(0.5, F + 1.0, 0.5),    // floating (no support)
                new Vector3(-3.1, F, 0.5),         // partially off the floor edge (no full support)
                new Vector3(0.5, F + 3.0, 0.5),    // high in the air
                new Vector3(2.5, F, 2.5)
        };
        for (Vector3 pos : positions) {
            Action[] ref = WaitAction.buildPrefixes(prof, cw, pos, 60);
            int refTicks = 0;
            if (ref != null) for (int i = 0; i < ref.length; i++) if (ref[i] != null) refTicks = i + 1;
            int got = WaitAction.validTicks(prof, cw, pos, 60);
            assertEquals(refTicks, got, "validTicks mismatch at " + pos);
            for (int k = 1; k <= refTicks; k++) {
                Action a = WaitAction.buildPrefix(prof, cw, pos, k);
                assertNotNull(a, "buildPrefix null at " + pos + " k=" + k);
                Action r = ref[k - 1];
                assertNotNull(r);
                assertEquals(r.kind(), a.kind());
                assertEquals(r.ticks(), a.ticks());
                assertEquals(r.cost(), a.cost());
                assertEquals(r.start(), a.start());
                assertEquals(r.end(), a.end());
                assertEquals(r.initialVelocity(), a.initialVelocity());
                assertEquals(r.terminalVelocity(), a.terminalVelocity());
                assertEquals(r.params(), a.params());
                assertEquals(r.trajectory().samples().size(), a.trajectory().samples().size());
                for (int i = 0; i < r.trajectory().samples().size(); i++) {
                    ActionTrajectory.Sample rs = r.trajectory().samples().get(i);
                    ActionTrajectory.Sample as = a.trajectory().samples().get(i);
                    assertEquals(rs.tick(), as.tick());
                    assertEquals(bits(rs.position().x()), bits(as.position().x()));
                    assertEquals(bits(rs.position().y()), bits(as.position().y()));
                    assertEquals(bits(rs.position().z()), bits(as.position().z()));
                    assertEquals(bits(rs.velocity().x()), bits(as.velocity().x()));
                    assertEquals(bits(rs.velocity().y()), bits(as.velocity().y()));
                    assertEquals(bits(rs.velocity().z()), bits(as.velocity().z()));
                    assertEquals(rs.onGround(), as.onGround());
                    assertEquals(rs.control(), as.control());
                }
            }
        }
    }

    @Test
    void validTicksMatchesBuildPrefixesWithoutSupportRequirement() {
        EnvironmentSnapshot snap = world();
        CollisionWorld cw = new CollisionWorld(snap);
        MovementProfile prof = profile(snap, false);
        Vector3[] positions = {
                new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 1.5),
                new Vector3(0.5, F + 1.0, 0.5), new Vector3(0.5, F + 3.0, 0.5)
        };
        for (Vector3 pos : positions) {
            Action[] ref = WaitAction.buildPrefixes(prof, cw, pos, 40);
            int refTicks = 0;
            if (ref != null) for (int i = 0; i < ref.length; i++) if (ref[i] != null) refTicks = i + 1;
            assertEquals(refTicks, WaitAction.validTicks(prof, cw, pos, 40), "mismatch at " + pos);
        }
    }
}
