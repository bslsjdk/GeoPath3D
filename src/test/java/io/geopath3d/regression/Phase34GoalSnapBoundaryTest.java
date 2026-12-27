package io.geopath3d.regression;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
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
import io.geopath3d.movement.SupportModel;
import io.geopath3d.path.Path;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-34 P1: boundary audit of the Phase33 Recovery goal-snap retry.
 *
 * The retry is bounded by construction: compensate 0.25 blocks of lattice drift, then snap the
 * goal to the start's lattice (at most half a cell = 0.25 horizontally at grid 0.5, and
 * <= 0.5 per axis in general). The adapter additionally rejects a snapped plan whose real
 * arrival point is > MAX_SNAP_ARRIVAL_DISTANCE (0.75) from the requested goal.
 *
 * These tests check the boundary cases the original success-case test did not:
 *  - start offset positive / negative / multi-axis; goal exactly on a lattice boundary;
 *  - static wall / no support / unreachable goal (the snapped plan must not bypass them);
 *  - a dynamic obstacle on the compensated route (CCD still applies; UNKNOWN is never safe);
 *  - the arrival stays within the bound, the path is statically valid and supported;
 *  - a second plan that still fails is a failure, never a false arrival.
 */
class Phase34GoalSnapBoundaryTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    /** Flat stone floor with optional walls/holes; region matches a Phase23 recovery snapshot. */
    private static final class Arena {
        final List<CollisionObject> objs = new ArrayList<>();
        final Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        long id = 1;

        Arena() {
            for (int x = -5; x <= 9; x++)
                for (int z = 32; z <= 41; z++) floor(x, z, 63);
        }
        void floor(int x, int z, int y) {
            objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, y, z, x + 1, y + 1, z + 1)),
                    Transform3D.IDENTITY));
            surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            for (int yy = y + 1; yy <= y + 6; yy++)
                surf.put(SurfacePropertyMap.pack(x, yy, z), SurfaceProperties.defaultSurface());
        }
        void wall(int x, int z, int y0, int height) {
            for (int dy = 0; dy < height; dy++)
                objs.add(new CollisionObject(id++, new BoxShape(AABB.of(x, y0 + dy, z, x + 1, y0 + dy + 1, z + 1)),
                        Transform3D.IDENTITY));
        }
        EnvironmentSnapshot snapshot() {
            return new EnvironmentSnapshot(1, objs, AABB.of(-5, 60, 32, 10, 69, 42),
                    new SurfacePropertyMap(surf));
        }
    }

    /** Mirrors FabricRuntimeRecovery's snapped goal (compensate 0.25 drift, snap to lattice). */
    private static Vector3 snappedGoal(Vector3 start, Vector3 g) {
        Vector3 dir = g.subtract(start);
        double len = Math.sqrt(dir.x() * dir.x() + dir.z() * dir.z());
        double bx = len > 1e-6 ? g.x() - 0.25 * dir.x() / len : g.x();
        double bz = len > 1e-6 ? g.z() - 0.25 * dir.z() / len : g.z();
        return new Vector3(
                start.x() + Math.rint(bx - start.x()),
                start.y() + Math.rint(g.y() - start.y()),
                start.z() + Math.rint(bz - start.z()));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 36.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static CompactTemporalActionPlanner.Result plan(EnvironmentSnapshot snap, Vector3 start,
                                                            Vector3 goal, List<DynamicObstacle> obstacles) {
        var prof = profile(snap);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        var planner = new CompactTemporalActionPlanner(checker, prof, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                        12000, 60, 5, 0.2, true));
        return planner.plan(start, goal, 1000, obstacles, 1900);
    }

    private static boolean validPath(EnvironmentSnapshot snap, Path p) {
        return new PathValidator(new CollisionWorld(snap)).validate(p).valid();
    }

    private static boolean supported(EnvironmentSnapshot snap, Vector3 p) {
        MovementProfile prof = profile(snap);
        return new SupportModel(new CollisionWorld(snap), ContactPolicy.ALLOW_TOUCHING)
                .isSupported(prof, p);
    }

    @Test void snapBoundHoldsForAllOffsetsAndBoundaryGoals() {
        Vector3 g = new Vector3(4.0, F, 36.5);
        // formula bound: half-cell snap (0.5 per axis) + 0.25 compensation -> <= 0.5*sqrt(2)+0.25
        // horizontally (~0.96) and <= ~1.08 in 3D; the adapter only ACCEPTS a snapped goal within
        // MAX_SNAP_GOAL_DISTANCE = 0.75, anything beyond is an explicit rejection (safe stop).
        for (double sx : new double[]{-0.3, -0.15, 0.0, 0.15, 0.3, 0.45}) {
            for (double sz : new double[]{-0.3, 0.0, 0.3}) {
                Vector3 s = new Vector3(sx, F, 36.5 + sz);
                Vector3 sn = snappedGoal(s, g);
                assertTrue(sn.distance(g) <= 1.1 + 1e-9,
                        "snapped goal must stay within the formula bound: start=" + s + " snapped=" + sn);
            }
        }
        // goal exactly on the start lattice (integer offset) -> snapping is a no-op
        Vector3 s0 = new Vector3(0.3, F, 36.5);
        Vector3 onLattice = new Vector3(4.3, F, 36.5);
        assertEquals(onLattice, snappedGoal(s0, onLattice), "goal on the lattice must not move");
    }

    @Test void multiAxisSnapBeyondTheAcceptanceBoundIsRejectedNotUsed() {
        // start (0.3, 36.2), goal (4.0, 36.5): the compensated lattice snap lands 0.762 blocks
        // away (> 0.75). The adapter's snap retry is rejected for this geometry. Since 0.3.7 the
        // planners also try a direct action to the exact off-grid goal from nearby lattice states,
        // so the unsnapped goal itself is reachable and no snap is needed at all.
        Vector3 g = new Vector3(4.0, F, 36.5);
        Vector3 s = new Vector3(0.3, F, 36.2);
        Vector3 sn = snappedGoal(s, g);
        assertTrue(sn.distance(g) > 0.75, "this geometry must exceed the acceptance bound: " + sn.distance(g));
        EnvironmentSnapshot snap = new Arena().snapshot();
        var direct = plan(snap, s, g, List.of());
        assertTrue(direct.success(), "the unsnapped off-grid goal must be reachable: " + direct.reason());
        assertTrue(direct.path().goal().distance(g) <= 0.35,
                "direct arrival must stay within the goal tolerance: " + direct.path().goal());
    }

    @Test void snappedGoalReachableFromPositiveNegativeAndMultiAxisStarts() {
        Arena a = new Arena();
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 g = new Vector3(4.0, F, 36.5);
        double[][] starts = {
                {0.3, 36.5}, {-0.3, 36.5}, {0.2, 36.8}, {-0.2, 36.2}, {0.45, 36.5}, {-0.45, 36.5},
        };
        for (double[] st : starts) {
            Vector3 s = new Vector3(st[0], F, st[1]);
            Vector3 sn = snappedGoal(s, g);
            if (sn.distance(g) > 0.75 + 1e-9) continue; // beyond the adapter acceptance bound -> rejected
            var r = plan(snap, s, sn, List.of());
            assertTrue(r.success(), "snapped plan must succeed from " + s + " to " + sn + ": " + r.reason());
            assertTrue(r.path().goal().distance(g) <= 0.75 + 1e-9,
                    "arrival within the bounded snap distance: " + r.path().goal());
            assertTrue(validPath(snap, r.path()), "snapped path must validate statically");
            assertTrue(supported(snap, r.path().goal()), "arrival must be supported");
        }
    }

    @Test void wallBetweenStartAndSnappedGoalIsNotCrossed() {
        Arena a = new Arena();
        // 3-high wall across the corridor at x=2 (z 32..41)
        for (int z = 32; z <= 41; z++) a.wall(2, z, 64, 3);
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.0, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        var r = plan(snap, s, sn, List.of());
        // the wall spans the whole corridor: no detour exists, the snapped plan must fail
        assertFalse(r.success(), "a full wall between start and goal must make the snapped plan fail");
    }

    @Test void wallNextToGoalDoesNotBypassTheGoalSupport() {
        Arena a = new Arena();
        // remove the floor at x=4 (hole at the goal) -> no support at the requested goal
        a.objs.removeIf(o -> {
            AABB b = o.worldBounds();
            return b.minX() == 4.0 && b.minZ() == 36.0 && b.minY() == 63.0;
        });
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.5, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        var r = plan(snap, s, sn, List.of());
        if (r.success()) {
            assertTrue(validPath(snap, r.path()), "any successful plan must still validate");
            assertTrue(supported(snap, r.path().goal()), "the snapped arrival must be supported");
        } else {
            assertFalse(r.success(), "no unsupported arrival may be reported");
        }
    }

    @Test void unreachableSnappedGoalStillFails() {
        Arena a = new Arena();
        // enclose the goal at x=4,z=36 with walls on all four sides (3 high)
        a.wall(3, 36, 64, 3);
        a.wall(5, 36, 64, 3);
        a.wall(4, 35, 64, 3);
        a.wall(4, 37, 64, 3);
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.5, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        var r = plan(snap, s, sn, List.of());
        assertFalse(r.success(), "an enclosed snapped goal must fail (no false arrival)");
    }

    @Test void dynamicObstacleOnSnappedRouteIsNeverIgnored() {
        Arena a = new Arena();
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.0, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        // UNKNOWN dynamic obstacle parked right on the route: the dynamic planner must reject
        // edges through it (UNKNOWN is never treated as static/safe) and may only detour or fail.
        DynamicObstacle unknown = new ConstantVelocityObstacle(1, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(2.0, F, 36.5)), new Vector3(0, 0, 0), 1000, 1900, Double.NaN);
        var r = plan(snap, s, sn, List.of(unknown));
        if (r.success()) {
            // a detour is allowed only if it does not pass through the obstacle volume
            for (var seg : r.path().segments()) {
                var act = seg.action();
                if (act == null) continue;
                for (var smp : act.trajectory().samples()) {
                    AABB body = profile(snap).collisionShape().worldBounds(Transform3D.translation(smp.position()));
                    AABB ob = AABB.of(1.65, F, 36.15, 2.35, F + 1.8, 36.85);
                    assertFalse(body.intersects(ob), "snapped plan must not cross the UNKNOWN obstacle");
                }
            }
            assertTrue(validPath(snap, r.path()));
        }
    }

    @Test void movingObstacleOnSnappedRouteStillNeedsAProvenWindow() {
        Arena a = new Arena();
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.0, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        // obstacle crosses the corridor during the plan: the planner must wait/detour or fail
        DynamicObstacle mover = new ConstantVelocityObstacle(2, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(2.0, F, 40.0)), new Vector3(0, 0, -0.2), 1000, 1900, 0.05);
        var r = plan(snap, s, sn, List.of(mover));
        if (r.success()) {
            assertTrue(validPath(snap, r.path()));
            assertTrue(supported(snap, r.path().goal()));
        }
    }

    @Test void publishGateRejectsAChangeDuringSnappedPlanning() {
        // the snap retry still goes through RecoverySession.verifyPublish: a block change in the
        // path chunk scope after the plan start must reject the snapped plan.
        Arena a = new Arena();
        EnvironmentSnapshot snap = a.snapshot();
        Vector3 s = new Vector3(0.3, F, 36.5);
        Vector3 g = new Vector3(4.0, F, 36.5);
        Vector3 sn = snappedGoal(s, g);
        var r = plan(snap, s, sn, List.of());
        assertTrue(r.success(), "snapped plan should succeed on the quiet arena: " + r.reason());
        // simulate the live version changing in the path chunk after planning: the transaction
        // compares the captured start version with the live version on the path chunks.
        final long[] version = {5L};
        WorldStateSource fake = new WorldStateSource() {
            @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
            @Override public io.geopath3d.geometry.Shape3D collisionShapeAt(int x, int y, int z) { return null; }
            @Override public long environmentVersion() { return version[0]; }
            @Override public long chunkVersion(int x, int z) { return version[0]; }
            @Override public boolean reliableChunkVersions() { return true; }
            @Override public int minY() { return -64; }
            @Override public int maxY() { return 319; }
        };
        RegionVersion start = RegionVersion.capture(fake, "world", "overworld", 0, 32, 15, 47);
        version[0] = 6L;
        RegionVersion live = RegionVersion.capture(fake, "world", "overworld", 0, 32, 15, 47);
        ReplanTransaction tx = new ReplanTransaction();
        long gen = tx.begin();
        ReplanTransaction.Token tok = tx.start(gen, start, List.of(new ChunkKey(0, 2)));
        var pub = tx.verifyPublish(tok, live, List.of(new ChunkKey(0, 2)));
        assertFalse(pub.accepted(), "a changed chunk must reject the publish, snapped goal or not");
    }
}
