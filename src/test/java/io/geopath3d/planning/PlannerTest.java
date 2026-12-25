package io.geopath3d.planning;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class PlannerTest {
    private static final AABB WORLD = AABB.of(-16, -16, -16, 32, 32, 32);

    private static MovementProfile profile() {
        return MovementProfile.builder("agent", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1.0).maxUpStep(1.0).maxDownStep(1.0).build();
    }

    private static EnvironmentSnapshot env(List<CollisionObject> objs, long rev) {
        return new EnvironmentSnapshot(rev, objs, WORLD);
    }

    private static CollisionObject box(long id, double x0, double y0, double z0, double x1, double y1, double z1) {
        return new CollisionObject(id, new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1)), io.geopath3d.math.Transform3D.IDENTITY);
    }

    private record Ctx(SearchContext sc, PathValidator validator) {}

    private static Ctx ctx(EnvironmentSnapshot env, GridSpec grid, SearchAlgorithm alg, SearchBudget budget, CancellationToken token) {
        MovementProfile p = profile();
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, p, ContactPolicy.ALLOW_TOUCHING);
        GridNeighborGenerator gen = new GridNeighborGenerator(grid);
        SearchContext sc = new SearchContext(budget, token, p, env, gen, checker);
        return new Ctx(sc, new PathValidator(world));
    }

    private static GridSpec grid(double res) {
        return GridSpec.uniform(new Vector3(0, 0, 0), res, AABB.of(-8, 0, -8, 16, 8, 16));
    }

    private static PathResult run(EnvironmentSnapshot env, Vector3 start, Vector3 goal, GridSpec grid, SearchAlgorithm alg, SearchBudget budget, CancellationToken token) {
        Ctx c = ctx(env, grid, alg, budget, token);
        GridSearchPlanner planner = new GridSearchPlanner(alg, grid, false);
        return planner.plan(c.sc, start, goal, c.validator);
    }

    @Test void emptySpaceDirectPathSucceeds() {
        EnvironmentSnapshot env = env(List.of(), 1);
        PathResult r = run(env, new Vector3(0.5, 0, 0.5), new Vector3(5.5, 0, 3.5), grid(1), SearchAlgorithm.AUTO, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, r.status(), r.diagnostics().toString());
        assertEquals(2, r.path().waypoints().size());
        assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
        assertEquals(new Vector3(0.5, 0, 0.5), r.path().start());
        assertEquals(new Vector3(5.5, 0, 3.5), r.path().goal());
    }

    @Test void singleObstacleProducesValidDetour() {
        EnvironmentSnapshot env = env(List.of(box(1, 2, 0, -1, 4, 3, 3)), 1);
        Vector3 start = new Vector3(0.5, 0, 0.5), goal = new Vector3(6.5, 0, 0.5);
        PathResult r = run(env, start, goal, grid(0.5), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, r.status(), r.diagnostics().toString());
        assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
        assertTrue(r.path().totalLength() > start.distance(goal));
        assertEquals(start, r.path().start());
        assertEquals(goal, r.path().goal());
    }

    @Test void startAndGoalBlocked() {
        EnvironmentSnapshot env = env(List.of(box(1, 0, 0, 0, 2, 2, 2)), 1);
        PathResult s = run(env, new Vector3(0.5, 0, 0.5), new Vector3(5, 0, 5), grid(1), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.START_BLOCKED, s.status());
        PathResult g = run(env, new Vector3(5.5, 0, 5.5), new Vector3(0.5, 0, 0.5), grid(1), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.GOAL_BLOCKED, g.status());
    }

    @Test void startEqualsGoalValidZeroLength() {
        EnvironmentSnapshot env = env(List.of(), 1);
        Vector3 p = new Vector3(1.5, 0, 1.5);
        PathResult r = run(env, p, p, grid(1), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, r.status());
        assertEquals(1, r.path().waypoints().size());
        assertEquals(0.0, r.path().totalLength(), 0.0);
    }

    @Test void noPathWhenEnclosed() {
        // wall at x=2 covering y 0..10 and z -8..16, start left, goal right.
        // PHASE-16: the wall must extend above the grid max y (8) so the agent cannot legally
        // walk over its top; with the corrected grazing-contact semantics a top-touching slide is
        // allowed under ALLOW_TOUCHING, so a wall ending exactly at the grid top no longer encloses.
        EnvironmentSnapshot env = env(List.of(box(1, 2, 0, -8, 3, 10, 16)), 1);
        PathResult r = run(env, new Vector3(0.5, 0, 0.5), new Vector3(6.5, 0, 0.5), grid(1), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.NO_PATH, r.status());
    }

    @Test void narrowPassageByResolution() {
        // gap of width 0.8 in a wall at x=3, between boxes z=[-8,1] and z=[1.8,16]; agent width 0.6
        List<CollisionObject> objs = List.of(
                box(1, 3, 0, -8, 4, 8, 1.0),
                box(2, 3, 0, 1.8, 4, 8, 16));
        EnvironmentSnapshot env = env(objs, 1);
        // fine grid finds passage
        PathResult fine = run(env, new Vector3(1.5, 0, 0.5), new Vector3(6.5, 0, 0.5), GridSpec.uniform(new Vector3(0, 0, 0), 0.2, AABB.of(-8, 0, -8, 16, 8, 16)),
                SearchAlgorithm.ASTAR, SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, fine.status(), fine.diagnostics().toString());
        // coarse grid (1.0) has no node inside the 0.8 gap at z=1.4 -> may fail; record outcome but must not claim success with invalid path
        PathResult coarse = run(env, new Vector3(1.5, 0, 0.5), new Vector3(6.5, 0, 0.5), grid(1.0), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        if (coarse.success()) assertEquals(Path.ValidationStatus.VALID, coarse.path().validationStatus());
    }

    @Test void agentTooLargeForPassageFails() {
        // gap 0.8; agent box 0.8 wide -> touching walls; with ALLOW_TOUCHING maybe pass, use 0.9 wide agent
        // PHASE-16: walls extend above the grid max y (8) so the oversized agent cannot walk over
        // the top; a grazing top-touching slide is legal under ALLOW_TOUCHING.
        List<CollisionObject> objs = List.of(
                box(1, 3, 0, -8, 4, 10, 1.0),
                box(2, 3, 0, 1.8, 4, 10, 16));
        EnvironmentSnapshot env = env(objs, 1);
        MovementProfile big = MovementProfile.builder("big", new BoxShape(AABB.of(-0.45, 0, -0.45, 0.45, 1.8, 0.45)))
                .maxHorizontalStep(1.0).maxUpStep(1.0).maxDownStep(1.0).build();
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, big, ContactPolicy.ALLOW_TOUCHING);
        // Tight bounds around the start/goal (the passage walls are identical): the grid cells
        // explored to prove NO_PATH are the same, without scanning 20 blocks of empty margin.
        GridSpec g = GridSpec.uniform(new Vector3(0, 0, 0), 0.2, AABB.of(-2, 0, -2, 10, 3, 10));
        SearchContext sc = new SearchContext(SearchBudget.of(20_000_000_000L, 2_000_000, 50_000_000, 2_000_000, 2_000_000), CancellationToken.none(), big, env, new GridNeighborGenerator(g), checker);
        PathResult r = new GridSearchPlanner(SearchAlgorithm.ASTAR, g, false).plan(sc, new Vector3(1.5, 0, 0.5), new Vector3(6.5, 0, 0.5), new PathValidator(world));
        assertEquals(PathStatus.NO_PATH, r.status());
    }

    @Test void budgetAndCancellation() {
        EnvironmentSnapshot env = env(List.of(box(1, 2, 0, -1, 4, 3, 3)), 1);
        Vector3 start = new Vector3(0.5, 0, 0.5), goal = new Vector3(6.5, 0, 0.5);
        PathResult budget = run(env, start, goal, grid(0.5), SearchAlgorithm.ASTAR, SearchBudget.of(5_000_000_000L, 2, 100000, 100000, 100000), CancellationToken.none());
        assertEquals(PathStatus.BUDGET_EXCEEDED, budget.status());
        CancellationToken token = new CancellationToken();
        token.cancel();
        PathResult cancelled = run(env, start, goal, grid(0.5), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), token);
        assertEquals(PathStatus.CANCELLED, cancelled.status());
        // collision budget
        PathResult colBudget = run(env, start, goal, grid(0.5), SearchAlgorithm.ASTAR, SearchBudget.of(5_000_000_000L, 100000, 3, 100000, 100000), CancellationToken.none());
        assertEquals(PathStatus.BUDGET_EXCEEDED, colBudget.status());
    }

    @Test void astarMatchesDijkstraOnSameGridGraph() {
        // random block obstacle field on a 6x4x6 grid; same edges, same costs
        List<CollisionObject> objs = new ArrayList<>();
        java.util.Random rnd = new java.util.Random(11L);
        long id = 1;
        for (int i = 0; i < 10; i++) {
            int x = rnd.nextInt(6), y = rnd.nextInt(3), z = rnd.nextInt(6);
            objs.add(box(id++, x, y, z, x + 1, y + 1, z + 1));
        }
        EnvironmentSnapshot env = env(objs, 1);
        GridSpec g = GridSpec.uniform(new Vector3(0, 0, 0), 1.0, AABB.of(0, 0, 0, 6, 4, 6));
        Vector3 start = new Vector3(0, 0, 0), goal = new Vector3(5, 0, 5);
        PathResult a = run(env, start, goal, g, SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        PathResult d = run(env, start, goal, g, SearchAlgorithm.DIJKSTRA, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(a.success(), d.success());
        if (a.success()) assertEquals(d.path().totalLength(), a.path().totalLength(), 1e-9);
    }

    @Test void thetaAndLazyThetaProduceValidPaths() {
        List<CollisionObject> objs = new ArrayList<>();
        objs.add(box(1, 3, 0, -2, 5, 3, 2));
        objs.add(box(2, 6, 0, 4, 8, 3, 8));
        EnvironmentSnapshot env = env(objs, 1);
        GridSpec g = GridSpec.uniform(new Vector3(0, 0, 0), 0.5, AABB.of(-2, 0, -4, 12, 6, 10));
        Vector3 start = new Vector3(0.25, 0, 0.25), goal = new Vector3(10.25, 0, 6.25);
        for (SearchAlgorithm alg : new SearchAlgorithm[]{SearchAlgorithm.ASTAR, SearchAlgorithm.THETA_STAR, SearchAlgorithm.LAZY_THETA_STAR}) {
            PathResult r = run(env, start, goal, g, alg, SearchBudget.of(20_000_000_000L, 300000, 10_000_000, 300000, 300000), CancellationToken.none());
            assertEquals(PathStatus.SUCCESS, r.status(), alg + " " + r.diagnostics());
            assertTrue(r.path().validationStatus() == Path.ValidationStatus.VALID, alg + " status");
            assertEquals(start, r.path().start());
            assertEquals(goal, r.path().goal());
        }
    }

    @Test void nonGridEndpointsPreserved() {
        EnvironmentSnapshot env = env(List.of(), 1);
        Vector3 start = new Vector3(0.13, 0.0, 0.27), goal = new Vector3(5.77, 0.0, 4.31);
        PathResult r = run(env, start, goal, grid(1), SearchAlgorithm.ASTAR, SearchBudget.unlimited(), CancellationToken.none());
        assertEquals(PathStatus.SUCCESS, r.status(), r.diagnostics().toString());
        assertEquals(start, r.path().start());
        assertEquals(goal, r.path().goal());
        assertEquals(Path.ValidationStatus.VALID, r.path().validationStatus());
    }
}
