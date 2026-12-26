package io.geopath3d.api;

import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.PathStatus;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.action.Action;
import io.geopath3d.action.ActionKind;
import io.geopath3d.action.ActionTrajectory;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.motion.MotionState;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.TemporalActionPlanner;
import io.geopath3d.runtime.TimedPath;
import io.geopath3d.runtime.WorldStateSource;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CapabilitiesPlanOutputTest {
    private static EnvironmentSnapshot flat(long revision, double half) {
        CollisionObject floor = new CollisionObject(1, new BoxShape(AABB.of(-half, -1, -half, half, 0, half)),
                Transform3D.IDENTITY);
        return new EnvironmentSnapshot(revision, List.of(floor), AABB.of(-half - 4, -4, -half - 4, half + 4, 16, half + 4));
    }

    private static PlannerRequest request(GeoPath3D api, EnvironmentSnapshot env, Vector3 start, Vector3 goal) {
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        return api.request().start(start).goal(goal).profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).build();
    }

    private static final class FakeSource implements WorldStateSource {
        long env;
        boolean reliable = true;
        long chunkVersion;

        FakeSource(long env, boolean reliable, long chunkVersion) {
            this.env = env; this.reliable = reliable; this.chunkVersion = chunkVersion;
        }

        @Override public ChunkState chunkState(int blockX, int blockZ) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) { return null; }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int blockX, int blockZ) { return chunkVersion; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public long chunkLifecycleVersion(int blockX, int blockZ) { return 0L; }
        @Override public Object worldIdentity() { return "world-1"; }
        @Override public String worldDimension() { return "overworld"; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 320; }
    }

    private static RegionVersion region(long env, boolean reliable, long chunkVersion, Vector3... points) {
        FakeSource source = new FakeSource(env, reliable, chunkVersion);
        Set<io.geopath3d.runtime.ChunkKey> keys = RegionVersion.pathChunkKeys(List.of(points), 0.9);
        return RegionVersion.captureForChunks(source, "world-1", "overworld", keys);
    }

    private static Path actionPath(long revision, Vector3 start, Vector3 end) {
        ActionTrajectory.Sample s0 = new ActionTrajectory.Sample(0, start, Vector3.ZERO, true,
                ActionTrajectory.Control.NONE);
        ActionTrajectory.Sample s1 = new ActionTrajectory.Sample(1, end, Vector3.ZERO, true,
                ActionTrajectory.Control.NONE);
        ActionTrajectory traj = new ActionTrajectory(List.of(s0, s1));
        Action action = new Action(ActionKind.WAIT, start, end, 1, Vector3.ZERO, Vector3.ZERO,
                MotionState.GROUNDED, MotionState.GROUNDED, traj, Map.of(), 1.0);
        PathSegment seg = PathSegment.ofAction(action);
        return Path.ofWithSegments(List.of(start, end), List.of(seg), MinecraftPlayerProfiles.standing(), revision)
                .withValidationStatus(Path.ValidationStatus.VALID, List.of());
    }

    private static PlayerState player(double x, double y, double z) {
        return PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true, false, false, false, false, false);
    }

    @Test
    void capabilitiesReportMatchesImplementedContract() {
        GeoPath3D api = new GeoPath3D();
        Capabilities caps = api.capabilities();
        assertEquals("1.0", caps.protocolVersion());
        for (GoalType t : GoalType.values()) assertTrue(caps.supportsGoalType(t), "goal type " + t);
        assertTrue(caps.supportsMovementMode(MovementMode.WALK));
        assertTrue(caps.supportsMovementMode(MovementMode.STEP_UP));
        assertTrue(caps.supportsMovementMode(MovementMode.JUMP));
        assertTrue(caps.supportsMovementMode(MovementMode.WAIT));
        assertTrue(caps.supportsMovementMode(MovementMode.STOP));
        assertTrue(caps.supportsMovementMode(MovementMode.LOOK_AT));
        assertFalse(caps.supportsMovementMode(MovementMode.SPRINT));
        assertFalse(caps.supportsMovementMode(MovementMode.SNEAK));
        assertFalse(caps.supportsMovementMode(MovementMode.SWIM));
        assertFalse(caps.supportsMovementMode(MovementMode.CLIMB));
        assertFalse(caps.supportsMovementMode(null));
        assertFalse(caps.supportsGoalType(null));
        assertEquals(600, caps.limits().maxScheduleLeadTicks());
        assertEquals(0.003, caps.limits().atRestVelocityThreshold());
        assertEquals(16, caps.limits().maxProgramDepth());
        assertEquals(1_000_000L, caps.limits().maxProgramSteps());
        assertEquals(1024, caps.limits().maxSnapshotBlocksPerSlice());
        assertTrue(caps.limits().defaultInteractionReach() > 0);
        assertThrows(UnsupportedOperationException.class, () -> caps.supportedGoalTypes().clear());
        assertNotNull(caps.motionModel());
        assertNotNull(caps.dynamicEntityModel());
        assertFalse(caps.worldStateRequirements().isEmpty());
        assertTrue(caps.supportedPlanKinds().contains("PROGRAM_COMPILE"));
        assertTrue(caps.supportedPlanKinds().contains("INTERACTION_PLACE"));
        assertTrue(caps.supportedPlanKinds().contains("INTERACTION_BREAK"));
        assertTrue(caps.supportedPlanKinds().contains("INTERACTION_CONTAINER"));
        assertTrue(caps.supportedPlanKinds().contains("INTERACTION_ENTITY"));
    }

    @Test
    void planOutputWrapsPathResultAndIsExecutableOnlyWhenValid() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(7, 8);
        PlanOutput out = api.planOutput(request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0)));
        assertEquals(PlanStatus.SUCCESS, out.status());
        assertTrue(out.executable());
        assertEquals("1.0", out.protocolVersion());
        assertTrue(out.planId() > 0);
        assertNotNull(out.path());
        assertEquals(7, out.environmentVersion());
        assertNull(out.resolvedGoal());
        assertNotNull(out.expectedMotionState());
        assertEquals(new Vector3(2, 0, 0), out.expectedMotionState().position());
        assertFalse(out.preconditions().isEmpty());
        assertTrue(out.preconditions().stream().anyMatch(p -> p.kind().equals("start_standable") && p.satisfied()));
        assertTrue(out.statistics() != null);

        PlanOutput out2 = api.planOutput(request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0)));
        assertTrue(out2.planId() > out.planId(), "plan ids are monotonic");
    }

    @Test
    void planOutputWithGoalSpecResolvesGoalAndRefusesBlockedGoal() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(3, 8);
        MovementProfile profile = MinecraftPlayerProfiles.standing();
        GoalContext ctx = new GoalContext(env, player(0, 0, 0), 0f, 12L, Map.of(), profile, 4.5, 1.62);
        PlannerRequest req = request(api, env, new Vector3(0, 0, 0), new Vector3(5, 0, 5));

        PlanOutput ok = api.planOutput(req, new GoalSpec.WorldPosition(new Vector3(2, 0, 0)), ctx, 42L);
        assertEquals(PlanStatus.SUCCESS, ok.status());
        assertTrue(ok.executable());
        assertEquals(42L, ok.requestId());
        assertNotNull(ok.resolvedGoal());
        assertEquals(new Vector3(2, 0, 0), ok.resolvedGoal().feetPosition());
        assertTrue(ok.preconditions().stream().anyMatch(p -> p.kind().equals("goal_resolved") && p.satisfied()));
        assertEquals(new Vector3(2, 0, 0), ok.path().goal());

        PlanOutput blocked = api.planOutput(req, new GoalSpec.WorldPosition(new Vector3(0, 5, 0)), ctx, 43L);
        assertEquals(PlanStatus.UNREACHABLE, blocked.status());
        assertFalse(blocked.executable());
        assertNull(blocked.resolvedGoal());
        assertTrue(blocked.diagnostics().stream().anyMatch(d -> d.contains("goal resolution status=UNREACHABLE")));
    }

    @Test
    void resolveGoalExposesResolutionThroughFacade() {
        GeoPath3D api = new GeoPath3D();
        EnvironmentSnapshot env = flat(1, 8);
        GoalContext ctx = new GoalContext(env, player(0, 0, 0), 0f, 1L, Map.of(),
                MinecraftPlayerProfiles.standing(), 4.5, 1.62);
        GoalResolution res = api.resolveGoal(new GoalSpec.WorldPosition(new Vector3(1, 0, 1)), ctx);
        assertEquals(GoalResolution.Status.RESOLVED, res.status());
        assertEquals(new Vector3(1, 0, 1), res.best().feetPosition());
    }

    @Test
    void planOutputFillsTimedPathRegionVersionAndValidity() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(7, 8);
        PlannerRequest req = request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        RegionVersion rv = region(7, true, 11, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        Path fixture = actionPath(7, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        TimedPath timed = TimedPath.of(fixture, 100L, 101L, 3L);

        PlanOutput out = api.planOutput(req, 77L, rv, timed, -1L);
        assertEquals(PlanStatus.SUCCESS, out.status());
        assertTrue(out.executable());
        assertEquals(77L, out.requestId());
        assertEquals(rv, out.regionVersion());
        assertEquals(timed, out.timedPath());
        assertEquals(timed.path(), out.path());
        assertEquals(100L + api.capabilities().limits().maxScheduleLeadTicks(), out.validUntilTick());
        assertEquals(7L, out.environmentVersion());
        assertTrue(out.preconditions().stream().anyMatch(p -> p.kind().equals("timed_path") && p.satisfied()));
        assertTrue(out.preconditions().stream().anyMatch(p -> p.kind().equals("region_version") && p.satisfied()));
        assertEquals(new Vector3(2, 0, 0), out.expectedMotionState().position());

        // explicit validity is preserved
        PlanOutput explicit = api.planOutput(req, 78L, rv, timed, 555L);
        assertEquals(555L, explicit.validUntilTick());
    }

    @Test
    void planOutputMarksStaleWhenRegionVersionOrTimedPathRevisionMismatch() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env7 = flat(7, 8);
        PlannerRequest req7 = request(api, env7, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        RegionVersion rv8 = region(8, true, 1, new Vector3(0, 0, 0), new Vector3(2, 0, 0));

        PlanOutput staleRegion = api.planOutput(req7, 1L, rv8, null, -1L);
        assertEquals(PlanStatus.STALE, staleRegion.status());
        assertFalse(staleRegion.executable());
        assertTrue(staleRegion.diagnostics().stream().anyMatch(d -> d.contains("regionVersion environmentVersion 8")));

        Path fixture8 = actionPath(8, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        TimedPath timed8 = TimedPath.of(fixture8, 10L, 11L, 0L);
        PlanOutput staleTimed = api.planOutput(req7, 2L, null, timed8, -1L);
        assertEquals(PlanStatus.STALE, staleTimed.status());
        assertFalse(staleTimed.executable());
        assertTrue(staleTimed.diagnostics().stream().anyMatch(d -> d.contains("timedPath path does not match")));
    }

    @Test
    void temporalResultMapsToPlanOutputAndRefusesInvalidPath() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        Path path = actionPath(7, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        TimedPath timed = TimedPath.of(path, 50L, 51L, 4L);
        RegionVersion rv = region(7, true, 3, new Vector3(0, 0, 0), new Vector3(2, 0, 0));

        TemporalActionPlanner.Result ok = new TemporalActionPlanner.Result(path, 51L, true, null, null, timed);
        PlanOutput out = api.planOutput(ok, 9L, rv, -1L);
        assertEquals(PlanStatus.SUCCESS, out.status());
        assertTrue(out.executable());
        assertEquals(timed, out.timedPath());
        assertEquals(rv, out.regionVersion());
        assertEquals(50L + api.capabilities().limits().maxScheduleLeadTicks(), out.validUntilTick());
        assertEquals(7L, out.environmentVersion());

        TemporalActionPlanner.Result noPath = new TemporalActionPlanner.Result(null, 0L, false, "no path", null, null);
        assertEquals(PlanStatus.NO_PATH, api.planOutput(noPath, 10L, null, -1L).status());
        TemporalActionPlanner.Result budget = new TemporalActionPlanner.Result(null, 0L, false,
                "max expansions budget exceeded", null, null);
        assertEquals(PlanStatus.BUDGET_EXCEEDED, api.planOutput(budget, 11L, null, -1L).status());
        TemporalActionPlanner.Result cancelled = new TemporalActionPlanner.Result(null, 0L, false,
                "cancelled", null, null);
        assertEquals(PlanStatus.CANCELLED, api.planOutput(cancelled, 12L, null, -1L).status());

        Path invalid = path.withValidationStatus(Path.ValidationStatus.INVALID, List.of("forced invalid"));
        TemporalActionPlanner.Result invalidResult = new TemporalActionPlanner.Result(invalid, 51L, true, null, null, null);
        PlanOutput invalidOut = api.planOutput(invalidResult, 13L, null, -1L);
        assertEquals(PlanStatus.INTERNAL_ERROR, invalidOut.status());
        assertFalse(invalidOut.executable());
        assertThrows(IllegalArgumentException.class, () -> api.planOutput((TemporalActionPlanner.Result) null, 1L, null, -1L));
    }

    @Test
    void planOutputRefusesUnreliableRegionAndMismatchedContextOrTimedPath() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        EnvironmentSnapshot env = flat(7, 8);
        PlannerRequest req = request(api, env, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        Path fixture = actionPath(7, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        TimedPath timed = TimedPath.of(fixture, 100L, 101L, 0L);

        RegionVersion unreliable = region(7, false, 0, new Vector3(0, 0, 0), new Vector3(2, 0, 0));
        PlanOutput stale = api.planOutput(req, 1L, unreliable, timed, -1L);
        assertEquals(PlanStatus.STALE, stale.status());
        assertFalse(stale.executable());
        assertTrue(stale.diagnostics().stream().anyMatch(d -> d.contains("not reliable")));

        TemporalActionPlanner.Result temporalOk = new TemporalActionPlanner.Result(fixture, 101L, true, null, null, timed);
        PlanOutput staleTemporal = api.planOutput(temporalOk, 2L, unreliable, -1L);
        assertEquals(PlanStatus.STALE, staleTemporal.status());
        assertFalse(staleTemporal.executable());

        // timedPath with a different path (same revision) is refused
        Path other = actionPath(7, new Vector3(0, 0, 0), new Vector3(3, 0, 0));
        TimedPath otherTimed = TimedPath.of(other, 100L, 101L, 0L);
        PlanOutput mismatch = api.planOutput(req, 3L, null, otherTimed, -1L);
        assertEquals(PlanStatus.STALE, mismatch.status());
        assertFalse(mismatch.executable());
        assertTrue(mismatch.diagnostics().stream().anyMatch(d -> d.contains("waypoints differ")));

        // goal context snapshot revision must match the request snapshot
        EnvironmentSnapshot env8 = flat(8, 8);
        GoalContext ctx8 = new GoalContext(env8, player(0, 0, 0), 0f, 12L, Map.of(),
                MinecraftPlayerProfiles.standing(), 4.5, 1.62);
        PlanOutput ctxMismatch = api.planOutput(req, new GoalSpec.WorldPosition(new Vector3(1, 0, 0)),
                ctx8, 4L, null, null, -1L);
        assertEquals(PlanStatus.STALE, ctxMismatch.status());
        assertTrue(ctxMismatch.diagnostics().stream().anyMatch(d -> d.contains("does not match request snapshot revision")));
    }

    @Test
    void planStatusMappingAndNullGuards() {
        GeoPath3D api = new GeoPath3D();
        assertThrows(IllegalArgumentException.class, () -> api.planOutput(null));
        assertThrows(IllegalArgumentException.class, () -> api.planOutput(
                request(api, flat(1, 4), new Vector3(0, 0, 0), new Vector3(1, 0, 0)), null, null, 1L));
        PlanOutput.Precondition p = new PlanOutput.Precondition("k", null, true);
        assertEquals("", p.detail());
        assertThrows(IllegalArgumentException.class, () -> new PlanOutput.Precondition(" ", "x", true));
        assertThrows(IllegalArgumentException.class, () -> new PlanOutput.Precondition(null, "x", true));
    }
}
