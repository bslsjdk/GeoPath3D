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
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * PHASE-38 step 3b: ActionGenerator now records trajectories in raw double buffers and uses the
 * allocation-free step path. The produced actions (the source of TimedPath/TimedAction values)
 * must stay bit-identical to the pre-rewrite behaviour: every sample of every accepted action
 * is replayed with the frozen {@code JumpDynamics.stepReference} and compared bit for bit.
 */
class ActionGeneratorEquivalenceTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot world() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1000;
        for (int x = -4; x <= 4; x++) for (int z = -4; z <= 4; z++) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
            for (int y = 64; y <= 70; y++) surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
        }
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(2, 64, 0, 3, 65, 1)), Transform3D.IDENTITY));
        surf.put(SurfacePropertyMap.pack(2, 64, 0), SurfaceProperties.defaultSurface());
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(0, 64, -2, 1, 64.5, -1)), Transform3D.IDENTITY));
        surf.put(SurfacePropertyMap.pack(0, 64, -2), SurfaceProperties.defaultSurface());
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(0, 64, 2, 1, 67, 3)), Transform3D.IDENTITY));
        objs.add(new CollisionObject(id++, new BoxShape(AABB.of(-2, 64, -2, -1, 65, -1)), Transform3D.IDENTITY));
        surf.put(SurfacePropertyMap.pack(-2, 64, -2), SurfaceProperties.defaultSurface());
        return new EnvironmentSnapshot(1, objs, AABB.of(-5, 62, -5, 6, 72, 6), new SurfacePropertyMap(surf));
    }

    private static String bits(double v) { return Long.toHexString(Double.doubleToLongBits(v)); }

    @Test
    void generatedTrajectoriesMatchReferenceDynamicsBitForBit() {
        EnvironmentSnapshot snap = world();
        CollisionWorld cw = new CollisionWorld(snap);
        PlayerState ps = PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
        EnvironmentMotionQuery env = new SnapshotMotionQuery(snap);
        MovementProfile profile = MinecraftPlayerProfiles.fromState(ps, P, env, true);
        ActionGenerator gen = new ActionGenerator(profile, cw);
        Vector3[] starts = {
                new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), new Vector3(0.5, F, -1.5),
                new Vector3(0.5, F, -2.5), new Vector3(-0.5, F, -0.5), new Vector3(2.5, F, 0.5),
                new Vector3(3.5, F, 1.5), new Vector3(0.5, F, 3.5),
                new Vector3(-1.5, F + 1, -1.5), new Vector3(2.5, F + 1, 0.5)
        };
        Vector3[] deltas = {
                new Vector3(0.5, 0, 0), new Vector3(0, 0, 0.5), new Vector3(-0.5, 0, 0), new Vector3(0, 0, -0.5),
                new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0.5, 1, 0), new Vector3(0, -0.5, 0),
                new Vector3(1, 0, 1), new Vector3(0.5, 0.5, 0.5), new Vector3(0, 0, 0), new Vector3(-1, 1, -1),
                new Vector3(0.25, 0, 0.25), new Vector3(2, 0, 0), new Vector3(0, -1, 0),
                new Vector3(1, -1, 0), new Vector3(0, -1, 1), new Vector3(-1, -1, 0), new Vector3(1.5, -1, 0.5)
        };
        int accepted = 0, rejected = 0, ticks = 0;
        for (Vector3 from : starts) {
            for (Vector3 d : deltas) {
                Vector3 to = new Vector3(from.x() + d.x(), from.y() + d.y(), from.z() + d.z());
                ActionGenerator.Result r = gen.generate(from, to, true);
                if (!r.ok()) { rejected++; continue; }
                accepted++;
                ticks += verifyAgainstReference(r.action(), profile, cw, env);
            }
            ActionGenerator.Result j = gen.generateJump(from,
                    new Vector3(from.x() + 0.5, from.y(), from.z() + 0.5));
            if (j.ok()) { accepted++; ticks += verifyAgainstReference(j.action(), profile, cw, env); } else rejected++;
            ActionGenerator.Result f = gen.generateFall(from,
                    new Vector3(from.x() + 1, from.y() - 1, from.z()));
            if (f.ok()) { accepted++; ticks += verifyAgainstReference(f.action(), profile, cw, env); } else rejected++;
        }
        assertTrue(accepted >= 50, "expected many accepted actions, got " + accepted);
        assertTrue(rejected >= 100, "expected rejected candidates, got " + rejected);
        assertTrue(ticks >= 500, "expected many replayed ticks, got " + ticks);
    }

    /** Replays the action's controls with the frozen reference step and compares every sample. */
    private static int verifyAgainstReference(Action action, MovementProfile profile,
                                              CollisionWorld cw, EnvironmentMotionQuery env) {
        List<ActionTrajectory.Sample> samples = action.trajectory().samples();
        float yaw = Float.parseFloat(action.params().get("yaw"));
        ActionTrajectory.Sample first = samples.get(0);
        JumpDynamics.State state = new JumpDynamics.State(first.position(), first.velocity(),
                first.onGround(), yaw, false);
        for (int i = 1; i < samples.size(); i++) {
            ActionTrajectory.Sample s = samples.get(i);
            ActionTrajectory.Control c = s.control();
            JumpDynamics.StepResult r = JumpDynamics.stepReference(P, cw, profile.collisionShape(),
                    state, new JumpDynamics.TickInput(c.forward(), c.sideways(), c.jumping()),
                    action.ticks(), env);
            assertTrue(r.ok(), "reference replay unsupported at tick " + i + ": " + r.reason());
            state = r.state();
            assertEquals(bits(s.position().x()), bits(state.position().x()), "px tick " + i);
            assertEquals(bits(s.position().y()), bits(state.position().y()), "py tick " + i);
            assertEquals(bits(s.position().z()), bits(state.position().z()), "pz tick " + i);
            assertEquals(bits(s.velocity().x()), bits(state.velocity().x()), "vx tick " + i);
            assertEquals(bits(s.velocity().y()), bits(state.velocity().y()), "vy tick " + i);
            assertEquals(bits(s.velocity().z()), bits(state.velocity().z()), "vz tick " + i);
            assertEquals(s.onGround(), state.onGround(), "onGround tick " + i);
        }
        return samples.size() - 1;
    }
}
