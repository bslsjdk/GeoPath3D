package io.geopath3d.mc;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;

import java.util.ArrayList;
import java.util.List;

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
        EnvironmentSnapshot env = snap.snapshot();
        Vector3 start = player.feet();
        // Planning grid must cover the loaded region only; never the unknown area.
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
        boolean ok = vr.valid() && plan.solutionValidated();
        List<String> notes = new ArrayList<>();
        notes.add("validator.valid=" + vr.valid());
        notes.add("segmentsChecked=" + vr.segmentsChecked());
        if (!snap.fullyLoaded()) notes.add("region not fully loaded: planning clipped to loaded columns");
        return new NavResult(plan, path, ok, snap.fullyLoaded(),
                snap.loadedColumns(), snap.unknownColumns(), String.join("; ", notes));
    }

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
        return new Revalidation(vr.valid(), revisionMatches, env.revision(), snap.fullyLoaded(),
                vr.failures());
    }

    public record NavResult(PathResult planning, Path path, boolean validated, boolean fullyLoaded,
                            int loadedColumns, int unknownColumns, String note) {
        static NavResult failed(PathStatus status, String note) {
            return new NavResult(PathResult.failure(status, null, new SearchStatistics(), -1, List.of(note)),
                    null, false, false, 0, 0, note);
        }
        public boolean usable() { return planning != null && planning.success() && path != null && validated; }
    }

    public record Revalidation(boolean geometryValid, boolean revisionMatches, long currentRevision,
                               boolean fullyLoaded, List<String> failures) {}
}
