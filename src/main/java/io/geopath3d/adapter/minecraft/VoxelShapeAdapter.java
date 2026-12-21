package io.geopath3d.adapter.minecraft;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Bridge between a game's voxel/collision shape and GeoPath3D geometry. The core never imports
 * game classes; the game side supplies AABBs in world coordinates via this interface.
 *
 * A Minecraft VoxelShape can decompose into multiple AABBs (stairs, slabs, fences are often
 * multi-box). Empty shapes contribute nothing. The adapter never assumes a full 1x1x1 cube.
 */
public final class VoxelShapeAdapter {
    /** Implemented by the game-side adapter; returns world-space AABB boxes of one block/shape. */
    public interface BoxProvider {
        List<AABB> boxes(int blockX, int blockY, int blockZ);
    }

    private final BoxProvider provider;

    public VoxelShapeAdapter(BoxProvider provider) {
        if (provider == null) throw new IllegalArgumentException("BoxProvider required");
        this.provider = provider;
    }

    /** Converts one block's collision boxes into a CompoundShape (or a single BoxShape). */
    public Shape3D blockShape(int x, int y, int z) {
        List<AABB> boxes = provider.boxes(x, y, z);
        if (boxes == null || boxes.isEmpty()) return null; // empty collision shape
        List<Shape3D> children = new ArrayList<>(boxes.size());
        for (AABB b : boxes) children.add(new BoxShape(b));
        if (children.size() == 1) return children.get(0);
        return new io.geopath3d.geometry.CompoundShape(children);
    }

    /** Converts a region of blocks into collision objects with stable ids, skipping empty shapes. */
    public List<io.geopath3d.environment.CollisionObject> collect(int minX, int minY, int minZ,
                                                                  int maxX, int maxY, int maxZ) {
        List<io.geopath3d.environment.CollisionObject> out = new ArrayList<>();
        long id = 1;
        for (int x = minX; x <= maxX; x++) {
            for (int y = minY; y <= maxY; y++) {
                for (int z = minZ; z <= maxZ; z++) {
                    Shape3D shape = blockShape(x, y, z);
                    if (shape == null) continue;
                    out.add(new io.geopath3d.environment.CollisionObject(
                            id++, shape, io.geopath3d.math.Transform3D.IDENTITY));
                }
            }
        }
        return out;
    }
}
