package io.geopath3d.adapter.minecraft;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;

import java.util.List;

/**
 * Minimal end-to-end adapter: game voxel shapes -> EnvironmentSnapshot -> DirectPath & A* ->
 * revalidation with the same snapshot. This is the acceptance chain from the task spec.
 * No game classes are imported; the game side implements VoxelShapeAdapter.BoxProvider.
 */
public final class MinecraftPathAdapter {
    private final GeoPath3D engine;
    private final MovementProfile profile;
    private final double gridResolution;

    public MinecraftPathAdapter(ContactPolicy policy, MovementProfile profile, double gridResolution) {
        this.engine = new GeoPath3D(policy);
        this.profile = profile;
        this.gridResolution = gridResolution;
    }

    public record Result(PathResult direct, PathResult astar, boolean revalidated) {}

    public Result plan(VoxelShapeAdapter.BoxProvider provider, AABB worldBounds,
                       Vector3 start, Vector3 goal, int minX, int minY, int minZ,
                       int maxX, int maxY, int maxZ) {
        List<io.geopath3d.environment.CollisionObject> objects =
                new VoxelShapeAdapter(provider).collect(minX, minY, minZ, maxX, maxY, maxZ);
        EnvironmentSnapshot snapshot = new EnvironmentSnapshot(1, objects, worldBounds);
        PlannerRequest directReq = engine.request()
                .start(start).goal(goal).profile(profile).environment(snapshot)
                .grid(GridSpec.uniform(Vector3.ZERO, gridResolution, worldBounds))
                .algorithm(SearchAlgorithm.DIRECT).build();
        PathResult direct = engine.direct(directReq);
        PlannerRequest astarReq = engine.request()
                .start(start).goal(goal).profile(profile).environment(snapshot)
                .grid(GridSpec.uniform(Vector3.ZERO, gridResolution, worldBounds))
                .algorithm(SearchAlgorithm.ASTAR).build();
        PathResult astar = engine.plan(astarReq);
        boolean revalidated = astar.success() && engine.validate(astar.path(), snapshot);
        return new Result(direct, astar, revalidated);
    }
}
