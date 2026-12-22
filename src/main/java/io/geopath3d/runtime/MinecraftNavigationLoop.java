package io.geopath3d.runtime;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * PHASE-16 real-world navigation loop:
 *   world state -> snapshot provider -> voxel adapter -> EnvironmentSnapshot
 *   -> MovementProfile -> GeoPath3D planner -> independent PathValidator -> output path.
 *
 * The loop never fabricates world data: the WorldStateSource is the game side. The planner and
 * validator use the SAME snapshot revision; a path is only returned as usable if the independent
 * validator confirms it and the snapshot was fully loaded over the path region.
 */
public final class MinecraftNavigationLoop {
    private final MinecraftWorldSnapshotProvider provider;
    private final GeoPath3D engine;
    private final ContactPolicy policy;

    public MinecraftNavigationLoop(WorldStateSource source, ContactPolicy policy) {
        if (source == null || policy == null) throw new IllegalArgumentException("source and policy required");
        this.provider = new MinecraftWorldSnapshotProvider(source);
        this.engine = new GeoPath3D(policy);
        this.policy = policy;
    }

    public MinecraftWorldSnapshotProvider provider() { return provider; }

    /**
     * Plans from the real player's feet to a target position inside the block region.
     * @return a result with the path, independent validation, and snapshot metadata.
     */
    public NavResult plan(PlayerState player, Vector3 goal,
                          int minX, int minY, int minZ, int maxX, int maxY, int maxZ,
                          double gridResolution, SearchBudget budget) {
        if (player == null || goal == null) throw new IllegalArgumentException("player and goal required");
        if (!player.groundNavigationEligible())
            return NavResult.failed(PathStatus.INVALID_INPUT,
                    "player state not eligible for ground navigation");
        MovementProfile profile = MinecraftPlayerProfiles.fromState(player);
        // Fast-fail: start and goal must lie in loaded chunks. Planning toward an unknown chunk
        // would only exhaust the search budget; unknown is not air.
        int goalBx = (int) Math.floor(goal.x()), goalBz = (int) Math.floor(goal.z());
        int startBx = (int) Math.floor(player.x()), startBz = (int) Math.floor(player.z());
        if (provider.chunkStateAt(startBx, startBz) != WorldStateSource.ChunkState.LOADED)
            return NavResult.failed(PathStatus.INVALID_INPUT, "start chunk is not loaded");
        if (provider.chunkStateAt(goalBx, goalBz) != WorldStateSource.ChunkState.LOADED)
            return NavResult.failed(PathStatus.GOAL_BLOCKED, "goal chunk is not loaded (unknown, not air)");
        MinecraftWorldSnapshotProvider.Result snap = provider.build(minX, minY, minZ, maxX, maxY, maxZ);
        ChunkCoverage coverage = snap.coverage();
        // PHASE-17: unknown columns are NOT free space. They carry no collision object in the
        // snapshot (the snapshot only contains known shapes), so the planner would treat them as
        // air. For planning we add explicit blocker volumes over unknown/updating chunk columns
        // intersected with the requested region. A loaded detour remains possible; a straight
        // crossing is impossible. Coverage is still verified independently at path level.
        EnvironmentSnapshot env = withUnknownBlockers(snap.snapshot(), coverage);
        Vector3 start = player.feet();
        // PHASE-17: the planning grid is the requested region, NOT a single enclosing AABB of the
        // loaded columns. Unknown chunks inside the region remain unknown and are rejected by the
        // path-level coverage check below; a loaded detour around them is still allowed.
        var grid = GridSpec.uniform(new Vector3(minX, minY, minZ), gridResolution, snap.loadedBounds());
        PlannerRequest req = engine.request().start(start).goal(goal).profile(profile)
                .environment(env).grid(grid).algorithm(SearchAlgorithm.ASTAR)
                .budget(budget == null ? SearchBudget.unlimited() : budget).build();
        PathResult plan = engine.plan(req);
        if (!plan.success()) {
            return new NavResult(plan, null, false, snap.fullyLoaded(),
                    snap.loadedColumns(), snap.unknownColumns(), "planning failed: " + plan.status());
        }
        Path path = plan.path();
        PathValidator validator = new PathValidator(
                new io.geopath3d.environment.CollisionWorld(env),
                new io.geopath3d.collision.ContinuousCollisionDetector(), policy);
        ValidationResult vr = validator.validate(path);
        // Path-level coverage: the player's real collision box swept along every segment must lie
        // entirely in known, scanned space. Geometric validity and coverage completeness are kept
        // as SEPARATE results; usable() requires both.
        CoverageCheck cov = checkCoverage(profile, path, coverage);
        boolean ok = vr.valid() && plan.solutionValidated() && cov.covered;
        List<String> notes = new ArrayList<>();
        notes.add("validator.valid=" + vr.valid());
        notes.add("segmentsChecked=" + vr.segmentsChecked());
        notes.add("coverage.complete=" + cov.covered);
        if (!cov.covered) notes.add("unknown/unsafe segment: " + cov.reason);
        if (!snap.fullyLoaded()) notes.add("region has unknown columns; loaded detours only");
        return new NavResult(plan, path, ok, snap.fullyLoaded(),
                snap.loadedColumns(), snap.unknownColumns(), String.join("; ", notes),
                vr.valid(), cov.covered);
    }

    /** Snapshot + solid blockers for unknown/updating columns (never treat unknown as air). */
    private static EnvironmentSnapshot withUnknownBlockers(EnvironmentSnapshot base, ChunkCoverage coverage) {
        if (coverage.fullyLoaded()) return base;
        List<io.geopath3d.environment.CollisionObject> objects = new ArrayList<>(base.objects());
        long id = 1_000_000_000L;
        for (Map.Entry<ChunkKey, WorldStateSource.ChunkState> e : coverage.chunkStates().entrySet()) {
            if (e.getValue() == WorldStateSource.ChunkState.LOADED) continue;
            ChunkKey ck = e.getKey();
            int x0 = Math.max(ck.x() * 16, coverage.requestMinX());
            int x1 = Math.min(ck.x() * 16 + 16, coverage.requestMaxX() + 1);
            int z0 = Math.max(ck.z() * 16, coverage.requestMinZ());
            int z1 = Math.min(ck.z() * 16 + 16, coverage.requestMaxZ() + 1);
            if (x1 <= x0 || z1 <= z0) continue;
            AABB block = AABB.of(x0, coverage.scanMinY(), z0, x1, coverage.scanMaxY() + 1, z1);
            objects.add(new io.geopath3d.environment.CollisionObject(id++,
                    new io.geopath3d.geometry.BoxShape(block), io.geopath3d.math.Transform3D.IDENTITY));
        }
        return new EnvironmentSnapshot(base.revision(), objects, base.worldBounds());
    }

    /** Sweeps the real player box along each segment and requires every swept volume to be covered. */
    private static CoverageCheck checkCoverage(MovementProfile profile, Path path, ChunkCoverage coverage) {
        var shape = profile.collisionShape();
        List<Vector3> pts = path.waypoints();
        for (int i = 0; i + 1 < pts.size(); i++) {
            AABB a = shape.worldBounds(io.geopath3d.math.Transform3D.translation(pts.get(i)));
            AABB b = shape.worldBounds(io.geopath3d.math.Transform3D.translation(pts.get(i + 1)));
            if (!coverage.coversSwept(a, b)) {
                return new CoverageCheck(false, "segment " + i + " swept volume leaves covered space");
            }
        }
        return new CoverageCheck(true, null);
    }

    private record CoverageCheck(boolean covered, String reason) {}

    /** Revalidates a previously produced path against a fresh snapshot (block changes/unload). */
    public Revalidation revalidate(Path path, int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
        if (path == null) throw new IllegalArgumentException("path required");
        MinecraftWorldSnapshotProvider.Result snap = provider.build(minX, minY, minZ, maxX, maxY, maxZ);
        EnvironmentSnapshot env = snap.snapshot();
        PathValidator validator = new PathValidator(
                new io.geopath3d.environment.CollisionWorld(env),
                new io.geopath3d.collision.ContinuousCollisionDetector(), policy);
        boolean revisionMatches = path.environmentRevision() == env.revision();
        ValidationResult vr = validator.validate(path, true); // geometry recheck independent of revision
        CoverageCheck cov = checkCoverage(path.movementProfile(), path, snap.coverage());
        return new Revalidation(vr.valid(), revisionMatches, env.revision(), snap.fullyLoaded(),
                vr.failures(), cov.covered);
    }

    public record NavResult(PathResult planning, Path path, boolean validated, boolean fullyLoaded,
                            int loadedColumns, int unknownColumns, String note,
                            boolean geometricValid, boolean coverageComplete) {
        public NavResult(PathResult planning, Path path, boolean validated, boolean fullyLoaded,
                         int loadedColumns, int unknownColumns, String note) {
            this(planning, path, validated, fullyLoaded, loadedColumns, unknownColumns, note,
                    validated, validated);
        }
        static NavResult failed(PathStatus status, String note) {
            return new NavResult(PathResult.failure(status, null, new SearchStatistics(), -1, List.of(note)),
                    null, false, false, 0, 0, note, false, false);
        }
        public boolean usable() { return planning != null && planning.success() && path != null
                && validated && geometricValid && coverageComplete; }
    }

    public record Revalidation(boolean geometryValid, boolean revisionMatches, long currentRevision,
                               boolean fullyLoaded, List<String> failures, boolean coverageComplete) {
        public boolean safe() { return geometryValid && coverageComplete; }
    }
}
