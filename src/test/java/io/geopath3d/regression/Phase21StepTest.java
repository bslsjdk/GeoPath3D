package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-21: step/stairs action generation with real collision sub-shapes. Single slab, 3/5/10
 * stairs, different directions, corners, slab + block height combinations, low ceiling, missing
 * support and over-limit rejection.
 */
class Phase21StepTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static ActionGenerator gen(CollisionWorld w) { return new ActionGenerator(PROFILE, w); }

    private static Vector3 v(double x, double y, double z) { return new Vector3(x, y, z); }

    @Test void singleSlabUpAndDown() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 20);
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        ActionGenerator.Result up = g.generate(v(0.5, F, 0.5), v(0.5, F + 0.5, 1.5), false);
        assertTrue(up.ok(), "slab up: " + up.reason());
        assertEquals(ActionKind.STEP_UP, up.action().kind());
        assertTrue(up.action().isMacroBoundary());
        assertEquals(F + 0.5, up.action().end().y(), 1e-9);
        ActionGenerator.Result down = g.generate(v(0.5, F + 0.5, 1.5), v(0.5, F, 0.5), false);
        assertTrue(down.ok(), "slab down: " + down.reason());
        assertEquals(ActionKind.STEP_DOWN, down.action().kind());
        assertEquals(F, down.action().end().y(), 1e-9);
    }

    @Test void fullBlockUpIsNotAStepButJumpReachesIt() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.0, 20);
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        ActionGenerator.Result noJump = g.generate(v(0.5, F, 0.5), v(0.5, F + 1.0, 1.5), false);
        assertFalse(noJump.ok(), "a full block is above stepHeight");
        ActionGenerator.Result jump = g.generate(v(0.5, F, 0.5), v(0.5, F + 1.0, 1.5), true);
        assertTrue(jump.ok(), "jump onto block: " + jump.reason());
        assertEquals(ActionKind.JUMP, jump.action().kind());
        assertEquals(F + 1.0, jump.action().end().y(), 1e-9);
    }

    private static Phase21Fixture.Env staircase(int steps, int dirX, int dirZ, double rise, double run) {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        for (int i = 0; i < steps; i++) {
            double top = F + (i + 1) * rise;
            double minX, maxX, minZ, maxZ;
            if (dirX > 0) { minX = i * run; maxX = (i + 1) * run; minZ = -2; maxZ = 2; }
            else if (dirX < 0) { minX = -(i + 1) * run; maxX = -i * run; minZ = -2; maxZ = 2; }
            else if (dirZ > 0) { minX = -2; maxX = 2; minZ = i * run; maxZ = (i + 1) * run; }
            else { minX = -2; maxX = 2; minZ = -(i + 1) * run; maxZ = -i * run; }
            env.box(minX, F, minZ, maxX, top, maxZ);
        }
        return env;
    }

    @Test void continuousStairsOf3_5_10StepsClimbAndDescend() {
        for (int steps : new int[]{3, 5, 10}) {
            for (int[] dir : new int[][]{{0, 1}, {1, 0}, {0, -1}, {-1, 0}}) {
                Phase21Fixture.Env env = staircase(steps, dir[0], dir[1], 0.5, 1.0);
                CollisionWorld w = env.world();
                ActionGenerator g = gen(w);
                // start on the floor just before the staircase, walk one step at a time to the top
                double x = dir[0] * -0.5, z = dir[1] * -0.5;
                Vector3 cur = v(x, F, z);
                for (int i = 0; i < steps; i++) {
                    Vector3 next = v(x + dir[0] * (i + 1), F + (i + 1) * 0.5, z + dir[1] * (i + 1));
                    ActionGenerator.Result r = g.generate(cur, next, false);
                    assertTrue(r.ok(), "steps=" + steps + " dir=" + dir[0] + "," + dir[1]
                            + " step=" + i + " reason=" + r.reason());
                    assertTrue(r.action().isMacroBoundary());
                    assertEquals(ActionKind.STEP_UP, r.action().kind());
                    cur = r.action().end();
                }
                // now descend the same way
                for (int i = steps - 1; i >= 0; i--) {
                    Vector3 next = v(x + dir[0] * i, F + i * 0.5, z + dir[1] * i);
                    ActionGenerator.Result r = g.generate(cur, next, false);
                    assertTrue(r.ok(), "descend steps=" + steps + " step=" + i + " reason=" + r.reason());
                    assertTrue(r.action().isMacroBoundary());
                    assertEquals(ActionKind.STEP_DOWN, r.action().kind());
                    cur = r.action().end();
                }
            }
        }
    }

    @Test void cornerTurnOnStairs() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        // first flight along +z, top platform at z 2..4
        env.box(-2, F, 0, 2, F + 0.5, 2);
        env.box(-2, F, 2, 2, F + 1.0, 4);
        // second flight along +x from the platform (z 2..4)
        env.box(2, F, 2, 4, F + 1.5, 4);
        env.box(4, F, 2, 6, F + 2.0, 4);
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        Vector3 p0 = v(0.5, F, -0.5);
        Vector3 p1 = v(0.5, F + 0.5, 1.5);
        Vector3 p2 = v(0.5, F + 1.0, 3.5);
        Vector3 p3 = v(2.5, F + 1.5, 3.5);
        Vector3 p4 = v(4.5, F + 2.0, 3.5);
        Vector3[] path = {p0, p1, p2, p3, p4};
        for (int i = 0; i < path.length - 1; i++) {
            ActionGenerator.Result r = g.generate(path[i], path[i + 1], false);
            assertTrue(r.ok(), "corner segment " + i + " reason=" + r.reason());
            assertEquals(ActionKind.STEP_UP, r.action().kind());
        }
    }

    @Test void slabAndFullBlockHeightCombination() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 0, 2, F + 0.5, 2);
        env.box(-2, F, 2, 2, F + 1.0, 4);
        env.box(-2, F, 4, 2, F + 1.5, 6);
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        Vector3 p0 = v(0.5, F, -0.5);
        Vector3 p1 = v(0.5, F + 0.5, 1.5);
        Vector3 p2 = v(0.5, F + 1.0, 3.5);
        Vector3 p3 = v(0.5, F + 1.5, 5.5);
        for (int i = 0; i < 3; i++) {
            Vector3 a = i == 0 ? p0 : i == 1 ? p1 : p2;
            Vector3 b = i == 0 ? p1 : i == 1 ? p2 : p3;
            ActionGenerator.Result r = g.generate(a, b, false);
            assertTrue(r.ok(), "mixed heights segment " + i + " reason=" + r.reason());
            assertEquals(ActionKind.STEP_UP, r.action().kind());
        }
    }

    @Test void lowCeilingBlocksStepUp() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 20);                 // slab
        env.box(-2, F + 1.2, 1, 2, F + 2.0, 20);           // ceiling 1.2 above floor: headroom only 0.7
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        ActionGenerator.Result r = g.generate(v(0.5, F, 0.5), v(0.5, F + 0.5, 1.5), false);
        assertFalse(r.ok(), "a low ceiling must block the step-up");
    }

    @Test void missingSupportRejectsAction() {
        Phase21Fixture.Env env = new Phase21Fixture.Env();
        env.box(-2, F - 1, -2, 2, F, 0.2);                 // floor ends at z=0.2, nothing beyond
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        ActionGenerator.Result r = g.generate(v(0.5, F, 0.0), v(0.5, F, 1.5), false);
        assertFalse(r.ok(), "no floor under the target");
    }

    @Test void overLimitHeightRejectedWithoutJump() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 1.5, 20);
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        ActionGenerator.Result r = g.generate(v(0.5, F, 0.5), v(0.5, F + 1.5, 1.5), false);
        assertFalse(r.ok());
        ActionGenerator.Result jump = g.generate(v(0.5, F, 0.5), v(0.5, F + 1.5, 1.5), true);
        assertFalse(jump.ok(), "1.5 blocks is above the jump height too");
    }

    @Test void fallFromHighLedgeIsGeneratedAndVerified() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, -2, 0, F + 3.0, 2);                 // high platform x<=0
        CollisionWorld w = env.world();
        ActionGenerator g = gen(w);
        Vector3 top = v(-0.5, F + 3.0, 0.5);
        // A standing body carries the vanilla residual vy=-0.0784, so walking off a 3-block
        // ledge with forward input carries it ~2.4 blocks forward before landing (real 1.21.1
        // physics; the old accumulation bug made it fall much shorter).
        Vector3 low = v(1.9, F, 0.5);
        ActionGenerator.Result r = g.generate(top, low, false);
        assertTrue(r.ok(), "fall off a 3-block ledge: " + r.reason());
        assertEquals(ActionKind.FALL, r.action().kind());
        assertTrue(r.action().isMacroBoundary());
        assertEquals(F, r.action().end().y(), 1e-9);
    }
}
