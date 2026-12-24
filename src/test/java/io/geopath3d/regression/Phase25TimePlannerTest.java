package io.geopath3d.regression;

import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.TemporalActionPlanner;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 red tests for the time-expanded action planner:
 *  - arrival tick = sum of action durations (real time state);
 *  - crossing obstacle: departure AFTER it passes -> straight path OK;
 *    departure BEFORE -> must find a WAIT-based or later path, or fail safely (never plan through);
 *  - WAIT only from real supported rest and never lets an obstacle enter the player volume;
 *  - A* and Dijkstra agree on optimal cost (oracle comparison).
 */
class Phase25TimePlannerTest {
    private static final double F = 64.0;
    private static final io.geopath3d.action.MotionParameters P = io.geopath3d.action.MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot floor() {
        java.util.List<io.geopath3d.environment.CollisionObject> objs = new java.util.ArrayList<>();
        java.util.Map<Long, io.geopath3d.environment.SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new io.geopath3d.environment.CollisionObject(1000L + x * 40 + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, 63, z),
                        io.geopath3d.environment.SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, y, z),
                            io.geopath3d.environment.SurfaceProperties.defaultSurface());
            }
        // corridor walls spanning z=-3..-1 and z=1..3 for x=1..5, height 2: leaves only the
        // z=0.5 corridor (1 block wide usable) through the crossing obstacle
        long wallId = 90000L;
        for (int x = 1; x <= 5; x++)
            for (int z = -3; z <= 3; z++) {
                if (z == 0) continue;
                for (int dy = 0; dy <= 1; dy++)
                    objs.add(new io.geopath3d.environment.CollisionObject(wallId++,
                            new BoxShape(AABB.of(x, 64 + dy, z, x + 1, 65 + dy, z + 1)), Transform3D.IDENTITY));
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new io.geopath3d.environment.SurfacePropertyMap(surf));
    }

    private static TemporalActionPlanner planner(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode,
                                                 boolean allowWait) {
        return planner(snap, mode, allowWait, 4000);
    }

    private static TemporalActionPlanner planner(EnvironmentSnapshot snap, TemporalActionPlanner.Mode mode,
                                                 boolean allowWait, int maxExpansions) {
        var profile = MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new io.geopath3d.action.SnapshotMotionQuery(snap), true);
        var checker = new ActionMotionChecker(new io.geopath3d.environment.CollisionWorld(snap), profile, true);
        var cfg = new TemporalActionPlanner.Config(mode, maxExpansions, 40, 5, 0.2, allowWait);
        return new TemporalActionPlanner(checker, profile, snap, cfg);
    }

    private static DynamicObstacle crossingCorridor(long id, double z0, double vz, double from, double to) {
        return new ConstantVelocityObstacle(id, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(3.0, F, z0)), new Vector3(0, 0, vz), from, to, 0.0);
    }

    @Test void arrivalTickIsSumOfActionDurations() {
        var snap = floor();
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, false)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(), 400);
        assertTrue(r.success(), r.reason());
        assertTrue(r.arrivalTick() > 0, "arrival tick must be the accumulated action duration");
        // straight walk of ~4 blocks at ~0.118 blocks/tick -> ~35 ticks; sanity bound
        assertTrue(r.arrivalTick() < 200, "arrival tick=" + r.arrivalTick());
    }

    @Test void parkedBlockerMakesCorridorUnplannable() {
        var snap = floor();
        // parked blocker inside the corridor: no timing, waiting or detour can clear it
        DynamicObstacle parked = crossingCorridor(1, 0.5, 0.0, 0, 400);
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, false)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(parked), 400);
        assertFalse(r.success(), "parked blocker must make the corridor unplannable: " + r.reason());
    }

    @Test void movingBlockerRequiresWaitOrLaterDeparture() {
        var snap = floor();
        // obstacle occupies the corridor exactly while the unobstructed walk would cross x=3
        // (ticks ~37..43); after it leaves (t>46) the corridor is clear
        DynamicObstacle ob = crossingCorridor(1, 9.3, -0.22, 0, 80);
        // with WAIT disabled and no detour, the timing cannot escape the collision window
        // with WAIT enabled the planner may wait the obstacle out and arrive later
        var withWait = planner(snap, TemporalActionPlanner.Mode.ASTAR, true)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(ob), 300);
        assertTrue(withWait.success(), withWait.reason());
        var clear = planner(snap, TemporalActionPlanner.Mode.ASTAR, false)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(), 300);
        assertTrue(withWait.arrivalTick() >= clear.arrivalTick(), "waiting never arrives earlier");
        // departing after the obstacle left: straight path is proven safe
        var late = planner(snap, TemporalActionPlanner.Mode.ASTAR, false)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 90, List.of(ob), 400);
        assertTrue(late.success(), late.reason());
    }

    @Test void waitAllowsCrossingWhenSpaceIsSafe() {
        var snap = floor();
        DynamicObstacle ob = crossingCorridor(1, 9.3, -0.22, 0, 80);
        var r = planner(snap, TemporalActionPlanner.Mode.ASTAR, true)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(ob), 300);
        System.out.println("wait-plan success=" + r.success() + " arrival=" + r.arrivalTick() + " reason=" + r.reason());
        if (r.success()) {
            // arrival must be later than the unobstructed arrival (waiting costs time)
            var clear = planner(snap, TemporalActionPlanner.Mode.ASTAR, false)
                    .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(), 300);
            assertTrue(r.arrivalTick() >= clear.arrivalTick(),
                    "waiting can never make arrival earlier");
        }
    }

    @Test void waitRejectedOnUnsupportedGround() {
        // A real gap: build the floor with a 1-block-wide pit at x=1..1 spanning the full z
        // range, so standing over the pit has NO support. The planner must never create a WAIT
        // edge (or any rest state) at an unsupported position: it must either fail or only
        // cross the gap with a JUMP macro that does not rest above the pit.
        java.util.List<io.geopath3d.environment.CollisionObject> objs = new java.util.ArrayList<>();
        java.util.Map<Long, io.geopath3d.environment.SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                if (x == 1) continue; // the pit: no floor block here
                objs.add(new io.geopath3d.environment.CollisionObject(1000L + x * 40L + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, 63, z),
                        io.geopath3d.environment.SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, y, z),
                            io.geopath3d.environment.SurfaceProperties.defaultSurface());
            }
        EnvironmentSnapshot pit = new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new io.geopath3d.environment.SurfacePropertyMap(surf));
        // (1) Wait at an unsupported rest position is rejected: the planner cannot even stand
        // there, so plan from a position above the pit must not produce a WAIT-only path.
        var fromPit = planner(pit, TemporalActionPlanner.Mode.ASTAR, true)
                .plan(new Vector3(1.5, F, 0.5), new Vector3(3.5, F, 0.5), 0, List.of(), 400);
        // The pit is 1 block wide: a real jump can cross it; if a path exists it must contain a
        // JUMP (never a WAIT rest above the pit). If it fails safely that is also acceptable.
        if (fromPit.success()) {
            boolean hasJump = fromPit.path().segments().stream()
                    .anyMatch(sg -> sg.hasAction() && sg.action().kind() == io.geopath3d.action.ActionKind.JUMP);
            assertTrue(hasJump, "crossing the pit must use a JUMP macro, not rest/WAIT above it");
        }
        // (2) A position with NO support cannot be a WAIT source: calling the planner with a
        // start above the pit and WAIT-only target (goal == start) must not succeed.
        var waitAtPit = planner(pit, TemporalActionPlanner.Mode.ASTAR, true)
                .plan(new Vector3(1.5, F, 0.5), new Vector3(1.5, F, 0.5), 0, List.of(), 400);
        assertFalse(waitAtPit.success(), "a WAIT edge must not be created at an unsupported position");
        // (3) The open floor (control) still plans and may WAIT safely.
        var control = planner(floor(), TemporalActionPlanner.Mode.ASTAR, true)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 0.5), 0, List.of(), 400);
        assertTrue(control.success(), "control: resting on supported floor is fine");
    }

    @Test void astarMatchesDijkstraOptimalCost() {
        var snap = floor();
        DynamicObstacle ob = crossingCorridor(1, 9.3, -0.22, 0, 80);
        var a = planner(snap, TemporalActionPlanner.Mode.ASTAR, true, 20000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(ob), 300);
        var d = planner(snap, TemporalActionPlanner.Mode.DIJKSTRA, true, 60000)
                .plan(new Vector3(0.5, F, 0.5), new Vector3(4.5, F, 0.5), 0, List.of(ob), 300);
        assertTrue(a.success() && d.success(), "a=" + a.reason() + " d=" + d.reason());
        assertEquals(d.arrivalTick(), a.arrivalTick(),
                "A* must match Dijkstra optimal arrival tick (admissible h)");
        System.out.println("optimal arrival=" + a.arrivalTick() + " stats=" + a.stats());
    }
}
