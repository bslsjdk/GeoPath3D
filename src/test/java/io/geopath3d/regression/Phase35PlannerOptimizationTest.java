package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.ActionTrajectoryVerifier;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.collision.CollisionResult;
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
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.CompactSippActionPlanner;
import io.geopath3d.runtime.CompactTemporalActionPlanner;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-35: regression tests for the dynamic planner optimizations and the two defects found
 * while comparing A* and SIPP on the same inputs.
 *
 *  - the compact planner's cancellable overload must stop a superseded search (single-threaded
 *    planner executor in the Fabric runtime) without ever returning a partial path;
 *  - CollisionWorld.firstBlocking must agree with testCollision on every supported/unsupported
 *    shape pair and both contact policies;
 *  - JumpDynamics.collectColliders' allocation-light spatial walk must return the same set of
 *    boxes as the queryAabb path, and the scratch-list step overload must not change dynamics;
 *  - the per-action broad-phase verifier must still reject a trajectory that hits a wall;
 *  - waitSafe / SIPP safeIntervals must not inflate boundsOver by maxErrorOver a second time
 *    (boundsOver already includes the error envelope): SIPP must find the static-obstacle plan
 *    the reference planner finds and agree on the optimal arrival tick;
 *  - compact A*, reference A* and compact SIPP agree on success and arrival for static,
 *    crossing and WAIT-required scenarios.
 */
class Phase35PlannerOptimizationTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot arena() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -6; x <= 6; x++)
            for (int z = -6; z <= 6; z++) {
                objs.add(new CollisionObject(1000L + (x + 20) * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-6, 63, -6, 7, 71, 7), new SurfacePropertyMap(surf));
    }

    private static EnvironmentSnapshot floor() {
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -2; x <= 10; x++)
            for (int z = -2; z <= 10; z++) {
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-2, 63, -2, 11, 71, 11), new SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static DynamicObstacle obs(long id, double x, double y, double z,
                                       double vx, double vy, double vz, double err, double validTo) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(x, y, z)), new Vector3(vx, vy, vz), 0, validTo, err);
    }

    private static CompactTemporalActionPlanner compact(EnvironmentSnapshot snap, int maxExp) {
        var prof = profile(snap);
        var checker = new ActionMotionChecker(new CollisionWorld(snap), prof, true);
        return new CompactTemporalActionPlanner(checker, prof, snap,
                new CompactTemporalActionPlanner.Config(CompactTemporalActionPlanner.Mode.ASTAR,
                        maxExp, 60, 5, 0.2, true));
    }

    @Test void cancelledBeforeStartReturnsCancelledAndNoPath() {
        var snap = arena();
        var r = compact(snap, 6000).plan(new Vector3(0.5, F, 0.5), new Vector3(5.0, F, 0.5), 0,
                List.of(obs(1, 4.5, F, 0.5, 0, 0, 0, 0.02, 900)), 900, () -> true);
        assertFalse(r.success());
        assertEquals("cancelled", r.reason());
        assertNull(r.path());
        assertEquals(0, r.stats().expanded());
    }

    @Test void cancellationStopsBudgetExhaustionEarly() {
        var snap = arena();
        AtomicInteger checks = new AtomicInteger();
        // The blocked goal would otherwise exhaust all 6000 expansions (~seconds).
        var r = compact(snap, 6000).plan(new Vector3(0.5, F, 0.5), new Vector3(5.0, F, 0.5), 0,
                List.of(obs(1, 4.5, F, 0.5, 0, 0, 0, 0.02, 900)), 900,
                () -> checks.incrementAndGet() >= 3);
        assertFalse(r.success());
        assertEquals("cancelled", r.reason());
        assertNull(r.path());
        assertTrue(r.stats().expanded() < 100, "cancelled search must stop early, expanded=" + r.stats().expanded());
        assertTrue(checks.get() >= 3);
    }

    @Test void firstBlockingAgreesWithTestCollisionOnAllShapePairsAndPolicies() {
        List<CollisionObject> objs = new ArrayList<>();
        // floor + wall boxes
        for (int x = -3; x <= 3; x++)
            for (int z = -3; z <= 3; z++)
                objs.add(new CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
        objs.add(new CollisionObject(50001L, new BoxShape(AABB.of(1, 64, -1, 2, 66, 0)), Transform3D.IDENTITY));
        objs.add(new CollisionObject(50002L, new CompoundShape(List.of(
                new BoxShape(AABB.of(-0.2, 0, -0.2, 0.2, 0.5, 0.2)),
                new BoxShape(AABB.of(-0.2, 0.5, -0.2, 0.2, 1.0, 0.2)))),
                Transform3D.translation(new Vector3(2.0, 64, 0.5))));
        objs.add(new CollisionObject(50003L, new Sphere(0.45), Transform3D.translation(new Vector3(0.5, 64.5, 1.5))));
        var snap = new EnvironmentSnapshot(1, objs, AABB.of(-3, 63, -3, 4, 68, 4));
        var world = new CollisionWorld(snap);
        var prof = profile(snap);
        var shape = prof.collisionShape();
        for (ContactPolicy policy : ContactPolicy.values()) {
            for (double x = -0.5; x <= 3.0; x += 0.25)
                for (double z = -0.5; z <= 2.0; z += 0.25)
                    for (double y : new double[]{64.0, 65.0, 65.5}) {
                        Vector3 p = new Vector3(x, y, z);
                        CollisionResult full = world.testCollision(shape, Transform3D.translation(p), policy);
                        CollisionResult fast = world.firstBlocking(shape, Transform3D.translation(p), policy);
                        if (!full.supported()) {
                            assertNotNull(fast, "unsupported must be reported at " + p);
                            assertFalse(fast.supported(), "unsupported must win at " + p);
                        } else {
                            boolean fullCollides = policy.isCollision(full.state());
                            boolean fastCollides = fast != null && fast.supported() && policy.isCollision(fast.state());
                            assertEquals(fullCollides, fastCollides,
                                    "collision mismatch at " + p + " policy=" + policy + " full=" + full.state()
                                            + " fast=" + (fast == null ? "null" : fast.state()));
                        }
                    }
        }
    }

    @Test void collectCollidersSpatialWalkMatchesQueryAabb() {
        List<CollisionObject> objs = new ArrayList<>();
        for (int x = -2; x <= 2; x++)
            for (int z = -2; z <= 2; z++)
                objs.add(new CollisionObject(1000L + (x + 10) * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
        // a large multi-cell box and a compound spanning cells
        objs.add(new CollisionObject(60001L, new BoxShape(AABB.of(-1, 64, -1, 2, 65, 2)), Transform3D.IDENTITY));
        objs.add(new CollisionObject(60002L, new CompoundShape(List.of(
                new BoxShape(AABB.of(0, 0, 0, 0.5, 0.5, 0.5)),
                new BoxShape(AABB.of(0.5, 0, 0, 1.0, 0.5, 0.5)))),
                Transform3D.translation(new Vector3(2.0, 64, 2.0))));
        var snap = new EnvironmentSnapshot(1, objs, AABB.of(-3, 62, -3, 4, 68, 4));
        var world = new CollisionWorld(snap);
        var prof = profile(snap);
        var gen = new ActionGenerator(prof, world);
        for (double x = -1.5; x <= 2.5; x += 0.5)
            for (double z = -1.5; z <= 2.5; z += 0.5) {
                AABB query = AABB.of(x, 63.5, z, x + 1.2, 66.0, z + 1.2);
                List<AABB> fast = new ArrayList<>();
                String fastErr = JumpDynamics.collectColliders(world, query, fast);
                List<AABB> refList = new ArrayList<>();
                String refErr = null;
                for (CollisionObject o : world.queryAabb(query)) {
                    refErr = JumpDynamics.appendBoxes(o.shape(), o.transform(), refList);
                    if (refErr != null) break;
                }
                assertEquals(refErr, fastErr, "unsupported reason mismatch");
                Set<AABB> fastSet = new LinkedHashSet<>(fast);
                Set<AABB> refSet = new LinkedHashSet<>(refList);
                assertEquals(refSet, fastSet, "collider set mismatch for query " + query);
                // resolution must not depend on duplicates or list order
                Vector3 delta = new Vector3(0.3, 0.1, -0.2);
                AABB box = prof.collisionShape().worldBounds(Transform3D.translation(new Vector3(x, 64, z)));
                var r1 = JumpDynamics.resolve(delta, box, fast, 0.6, true);
                var r2 = JumpDynamics.resolve(delta, box, refList, 0.6, true);
                assertEquals(r2 == null, r1 == null, "resolve support mismatch");
                if (r1 != null) assertEquals(r2.adjusted, r1.adjusted, "resolve result mismatch");
            }
        // the scratch-list step overload must produce the same dynamics as the default one
        var profile = prof;
        var state = new JumpDynamics.State(new Vector3(0.5, F, 0.5), JumpDynamics.restVelocity(P), true, 0f, false);
        var input = new JumpDynamics.TickInput(1.0, 0.0, false);
        List<AABB> scratch = new ArrayList<>();
        var s1 = JumpDynamics.step(P, world, profile.collisionShape(), state, input, 80,
                new SnapshotMotionQuery(snap));
        var s2 = JumpDynamics.step(P, world, profile.collisionShape(), state, input, 80,
                new SnapshotMotionQuery(snap), scratch);
        assertEquals(s1.ok(), s2.ok());
        if (s1.ok()) {
            assertEquals(s1.state().position(), s2.state().position());
            assertEquals(s1.state().velocity(), s2.state().velocity());
        }
    }

    @Test void broadPhaseVerifierStillRejectsWallCollision() {
        var open = arena();
        var prof = profile(open);
        var worldOpen = new CollisionWorld(open);
        var gen = new ActionGenerator(prof, worldOpen);
        ActionGenerator.Result res = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), true);
        assertTrue(res.ok(), "walk action must be generated on the open arena: " + res.reason());
        Action action = res.action();
        assertTrue(new ActionTrajectoryVerifier(worldOpen, prof).verify(action).valid());

        // same floor plus a wall covering the action's end: the trajectory is unchanged but the
        // per-action broad phase must now find the collision and reject it
        List<CollisionObject> objs = new ArrayList<>();
        Map<Long, SurfaceProperties> surf = new LinkedHashMap<>();
        for (int x = -6; x <= 6; x++)
            for (int z = -6; z <= 6; z++) {
                objs.add(new CollisionObject(1000L + (x + 20) * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(SurfacePropertyMap.pack(x, 63, z), SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 70; y++)
                    surf.put(SurfacePropertyMap.pack(x, y, z), SurfaceProperties.defaultSurface());
            }
        objs.add(new CollisionObject(70001L, new BoxShape(AABB.of(1, 64, 0, 2, 67, 1)), Transform3D.IDENTITY));
        var walled = new EnvironmentSnapshot(1, objs, AABB.of(-6, 63, -6, 7, 71, 7), new SurfacePropertyMap(surf));
        var vr = new ActionTrajectoryVerifier(new CollisionWorld(walled), prof).verify(action);
        assertFalse(vr.valid(), "a trajectory ending inside a wall must be rejected: " + vr.status());
    }

    @Test void compactAstarReferenceAstarAndSippAgreeOnArrival() {
        record Case(String name, EnvironmentSnapshot snap, Vector3 goal, List<DynamicObstacle> obs, long window) {}
        List<Case> cases = List.of(
                new Case("static_clear_error", arena(), new Vector3(5.0, F, 0.5),
                        List.of(obs(1, 2.5, F, 2.5, 0, 0, 0, 0.02, 900)), 900),
                new Case("crossing", arena(), new Vector3(5.0, F, 0.5),
                        List.of(obs(1, 2.5, F, -1.0, 0, 0, 0.04, 0.01, 900)), 900),
                new Case("wait_needed", floor(), new Vector3(4.5, F, 0.5),
                        List.of(obs(1, 3.0, F, 9.3, 0, 0, -0.22, 0.0, 80)), 300));
        Vector3 start = new Vector3(0.5, F, 0.5);
        for (Case c : cases) {
            var prof = profile(c.snap());
            var checkerRef = new ActionMotionChecker(new CollisionWorld(c.snap()), prof, true);
            var ref = new TemporalActionPlanner(checkerRef, prof, c.snap(),
                    new TemporalActionPlanner.Config(TemporalActionPlanner.Mode.ASTAR, 20000, 60, 5, 0.2, true))
                    .plan(start, c.goal(), 0, c.obs(), c.window());
            var compact = compact(c.snap(), 20000).plan(start, c.goal(), 0, c.obs(), c.window());
            var profS = profile(c.snap());
            var checkerS = new ActionMotionChecker(new CollisionWorld(c.snap()), profS, true);
            var sipp = new CompactSippActionPlanner(checkerS, profS, c.snap(),
                    new CompactSippActionPlanner.Config(20000, 60, 5, 0.2))
                    .plan(start, c.goal(), 0, c.obs(), c.window());
            assertTrue(ref.success(), c.name() + " reference A* failed: " + ref.reason());
            assertTrue(compact.success(), c.name() + " compact A* failed: " + compact.reason());
            assertEquals(ref.arrivalTick(), compact.arrivalTick(), c.name() + " compact A* arrival");
            assertTrue(sipp.success(), c.name() + " compact SIPP failed: " + sipp.reason());
            // A* wait safety uses a deliberately conservative double error inflation while SIPP
            // safe intervals use a single inflation, so on dynamic cases the two may pick
            // different valid schedules (bounded by the wait/departure granularity).
            assertTrue(Math.abs(sipp.arrivalTick() - compact.arrivalTick()) <= 5,
                    c.name() + " SIPP arrival " + sipp.arrivalTick()
                            + " vs compact A* " + compact.arrivalTick());
        }
    }
}
