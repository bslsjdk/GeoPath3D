package io.geopath3d.runtime;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-20: Minecraft-free ground-support check for a live world source, using the real
 * per-block collision shapes (multi-box preserved) and the core {@link SupportModel}.
 *
 * The check never uses a block's enclosing bounding box: only the actual collision boxes
 * (e.g. the two boxes of a fence, the boxes of a stair, the top of a slab) can provide support.
 * Any block under the player footprint whose chunk is not LOADED makes the result false:
 * unknown space is never ground.
 */
public final class LocalSupportQuery {
    private LocalSupportQuery() {}

    /**
     * @param probeDepth how far below the feet a supporting surface may be (vanilla standing
     *                   tolerance; 0.05 matches the movement profile's groundSupportProbe)
     */
    public static boolean isSupported(WorldStateSource source, PlayerState state, double probeDepth) {
        if (source == null || state == null) throw new IllegalArgumentException("source and state required");
        if (!state.groundNavigationEligible()) return false;
        MovementProfile profile = MinecraftPlayerProfiles.fromState(state);
        double half = state.width() / 2.0;
        // Slightly expand the footprint so edge contact is detected the same way as vanilla.
        double eps = 1e-6;
        double minX = state.x() - half - eps, maxX = state.x() + half + eps;
        double minZ = state.z() - half - eps, maxZ = state.z() + half + eps;
        double footY = state.y();
        double minY = footY - Math.max(probeDepth, profile.groundSupportProbe()) - 0.01;
        int x0 = (int) Math.floor(minX), x1 = (int) Math.floor(maxX);
        // A tall block (fence, wall) starts below the probe band but its top is inside it, so
        // include the block layer below the lowest probe layer as well.
        int y0 = (int) Math.floor(minY) - 1, y1 = (int) Math.floor(footY);
        int z0 = (int) Math.floor(minZ), z1 = (int) Math.floor(maxZ);
        List<CollisionObject> objects = new ArrayList<>();
        long id = 1;
        for (int x = x0; x <= x1; x++) {
            for (int z = z0; z <= z1; z++) {
                if (source.chunkState(x, z) != WorldStateSource.ChunkState.LOADED) return false;
            }
        }
        for (int x = x0; x <= x1; x++) {
            for (int y = y0; y <= y1; y++) {
                for (int z = z0; z <= z1; z++) {
                    Shape3D shape = source.collisionShapeAt(x, y, z);
                    if (shape != null) objects.add(new CollisionObject(id++, shape, Transform3D.IDENTITY));
                }
            }
        }
        if (objects.isEmpty()) return false;
        AABB bounds = AABB.of(minX, minY, minZ, maxX, footY + state.height(), maxZ);
        EnvironmentSnapshot snapshot = new EnvironmentSnapshot(0, objects, bounds);
        SupportModel model = new SupportModel(new io.geopath3d.environment.CollisionWorld(snapshot));
        return model.isSupported(profile, state.feet());
    }

    /** Default probe depth used by the Fabric adapter (0.05, matching the movement profile). */
    public static boolean isSupported(WorldStateSource source, PlayerState state) {
        return isSupported(source, state, 0.05);
    }
}
