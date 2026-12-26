package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.planning.SearchBudget;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-34: real-client Phase21 stairs_up/stairs_down failed because the planner preferred
 * JUMP/FALL over the walkable staircase:
 *  - a jump covers ~1.2 blocks in 16 ticks vs 19 ticks for a 1-block STEP_UP, so a pure tick
 *    cost made the tick-optimal planner jump up the stairs;
 *  - walking down three 0.5 slabs was classified FALL because the TOTAL dy was 1.5 > stepHeight,
 *    even though every single drop was 0.5 (a STEP_DOWN chain).
 *
 * These tests pin the selection and classification: the staircase is climbed with STEP_UP and
 * descended with STEP_DOWN, while a real 1-block jump / 2-block fall is still generated when it
 * is the only way. Time (ticks / trajectories) is unchanged; only the static selection cost
 * carries a JUMP/FALL penalty.
 */
class Phase34StairSelectionTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static PathResult plan(Phase21Fixture.Env env, Vector3 start, Vector3 goal) {
        GeoPath3D engine = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        var snap = env.world().snapshot();
        var grid = GridSpec.uniform(new Vector3(-8, F - 2, -8), 0.5, snap.worldBounds());
        PlannerRequest req = engine.request().start(start).goal(goal).profile(PROFILE)
                .environment(snap).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                .budget(SearchBudget.unlimited()).build();
        return engine.plan(req);
    }

    private static List<ActionKind> kinds(PathResult r) {
        List<ActionKind> out = new ArrayList<>();
        for (PathSegment s : r.path().segments()) if (s.action() != null) out.add(s.action().kind());
        return out;
    }

    private static Phase21Fixture.Env stairsUp() {
        // acceptance geometry: bottom slab (2,64,0) top 64.5; top slab (3,64,0) top 65.0;
        // bottom slab (4,65,0) top 65.5
        return new Phase21Fixture.Env().floor()
                .box(2, F, 0, 3, F + 0.5, 1)
                .box(3, F + 0.5, 0, 4, F + 1.0, 1)
                .box(4, F + 1.0, 0, 5, F + 1.5, 1);
    }

    private static Phase21Fixture.Env stairsDown() {
        // acceptance geometry: 3-high platform dx 2..3 (top 67), then slabs at 66.5, 66.0, 65.5
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        for (int x = 2; x <= 3; x++)
            for (int z = -1; z <= 1; z++)
                for (int dy = 0; dy <= 2; dy++)
                    env.box(x, F + dy, z, x + 1, F + 1 + dy, z + 1);
        env.box(4, F + 2, 0, 5, F + 2.5, 1);
        env.box(5, F + 1.5, 0, 6, F + 2.0, 1);
        env.box(6, F + 1.0, 0, 7, F + 1.5, 1);
        return env;
    }

    @Test void stairsUpIsClimbedWithStepUpAndNoJump() {
        PathResult r = plan(stairsUp(), new Vector3(0.5, F, 0.5), new Vector3(4.5, F + 1.5, 0.5));
        assertTrue(r.success(), "stairs_up plan failed: " + r.status());
        List<ActionKind> k = kinds(r);
        assertTrue(k.contains(ActionKind.STEP_UP), "must contain STEP_UP: " + k);
        assertFalse(k.contains(ActionKind.JUMP), "a walkable staircase must not jump: " + k);
    }

    @Test void stairsDownIsDescendedWithStepDownAndNoFall() {
        PathResult r = plan(stairsDown(), new Vector3(2.5, F + 3.0, 0.5), new Vector3(6.5, F + 1.5, 0.5));
        assertTrue(r.success(), "stairs_down plan failed: " + r.status());
        List<ActionKind> k = kinds(r);
        assertTrue(k.contains(ActionKind.STEP_DOWN), "must contain STEP_DOWN: " + k);
        assertFalse(k.contains(ActionKind.FALL), "a walkable staircase must not be a FALL: " + k);
    }

    @Test void genuineDropIsStillAFall() {
        // 2-block-high platform with the goal on the floor: a real 2-block drop, no stairs.
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor()
                .box(2, F, 0, 3, F + 2.0, 1);
        PathResult r = plan(env, new Vector3(2.5, F + 2.0, 0.5), new Vector3(5.5, F, 0.5));
        assertTrue(r.success(), "drop plan failed: " + r.status());
        List<ActionKind> k = kinds(r);
        assertTrue(k.contains(ActionKind.FALL), "a 2-block drop must stay FALL: " + k);
    }

    @Test void oneBlockPlatformStillNeedsAJump() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor()
                .box(2, F, 0, 4, F + 1.0, 1);
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(2.5, F + 1.0, 0.5));
        assertTrue(r.success(), "jump plan failed: " + r.status());
        List<ActionKind> k = kinds(r);
        assertTrue(k.contains(ActionKind.JUMP), "a 1-block platform needs a JUMP: " + k);
    }

    @Test void jumpAndFallCostsCarryARiskPenaltyButStepsDoNot() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor()
                .box(2, F, 0, 4, F + 1.0, 1);
        // jump onto the 1-block platform
        PathResult r = plan(env, new Vector3(0.5, F, 0.5), new Vector3(2.5, F + 1.0, 0.5));
        assertTrue(r.success());
        for (PathSegment s : r.path().segments()) {
            Action a = s.action();
            if (a == null) continue;
            if (a.kind() == ActionKind.JUMP)
                assertTrue(a.cost() >= a.ticks() + 12.0 - 1e-9, "JUMP cost must carry the penalty: " + a.cost());
            if (a.kind() == ActionKind.STEP_UP || a.kind() == ActionKind.WALK)
                assertEquals(a.ticks(), a.cost(), 1e-9, "walk/step cost is ticks");
        }
    }
}
