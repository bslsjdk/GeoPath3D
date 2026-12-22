package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.math.Transform3D;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.BlockGetter;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.phys.shapes.CollisionContext;
import net.minecraft.world.phys.shapes.VoxelShape;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-16: REAL Minecraft collision-shape adapter.
 * BlockState.getCollisionShape(...) -> VoxelShape -> toAabbs() -> world-space GeoPath3D AABB.
 *
 * Rules enforced here (game-side only; core never imports Minecraft):
 *  - All boxes of a VoxelShape are preserved as separate child boxes (CompoundShape).
 *    A union AABB is NEVER substituted for the multi-box structure.
 *  - Local block coordinates are offset by the block position exactly once.
 *  - Empty collision shape returns null (no obstacle), not an empty BoxShape.
 *  - Context (ShapeContext / CollisionContext) is passed from the caller for context-dependent
 *    shapes (doors, fences, scaffolding, powder snow).
 *  - Only the COLLISION shape is used; render/outline shapes are never read here.
 *  - Invalid/NaN coordinates throw IllegalArgumentException.
 */
public final class MinecraftVoxelShapeAdapter {

    private MinecraftVoxelShapeAdapter() {}

    /** Converts a real BlockState collision shape at a block position into a world-space Shape3D. */
    public static Shape3D shapeAt(BlockGetter level, BlockPos pos, CollisionContext ctx) {
        if (level == null || pos == null || ctx == null)
            throw new IllegalArgumentException("level, pos and context required");
        if (Math.abs((long) pos.getX()) > 30_000_000L || Math.abs((long) pos.getZ()) > 30_000_000L
                || Math.abs((long) pos.getY()) > 30_000_000L)
            throw new IllegalArgumentException("block position out of world bounds: " + pos);
        BlockState state = level.getBlockState(pos);
        VoxelShape shape = state.getCollisionShape(level, pos, ctx);
        if (shape == null || shape.isEmpty()) return null;
        List<net.minecraft.world.phys.AABB> boxes = shape.toAabbs();
        if (boxes.isEmpty()) return null;
        List<Shape3D> children = new ArrayList<>(boxes.size());
        for (net.minecraft.world.phys.AABB b : boxes) {
            double x0 = pos.getX() + b.minX, y0 = pos.getY() + b.minY, z0 = pos.getZ() + b.minZ;
            double x1 = pos.getX() + b.maxX, y1 = pos.getY() + b.maxY, z1 = pos.getZ() + b.maxZ;
            if (!finite(x0, y0, z0, x1, y1, z1))
                throw new IllegalArgumentException("non-finite collision box from " + state + " at " + pos);
            if (x1 <= x0 || y1 <= y0 || z1 <= z0) continue; // degenerate box
            children.add(new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1)));
        }
        if (children.isEmpty()) return null;
        if (children.size() == 1) return children.get(0);
        return new CompoundShape(children);
    }

    private static boolean finite(double... v) {
        for (double d : v) if (!Double.isFinite(d)) return false;
        return true;
    }

    /**
     * Collects collision objects for a block region. Unloaded / missing chunks must be handled by
     * the caller (see MinecraftWorldSnapshotProvider) - this method only reads loaded blocks.
     */
    public static List<CollisionObject> collectRegion(BlockGetter level, CollisionContext ctx,
                                                      int minX, int minY, int minZ,
                                                      int maxX, int maxY, int maxZ) {
        List<CollisionObject> out = new ArrayList<>();
        long id = 1;
        for (int x = minX; x <= maxX; x++) {
            for (int y = minY; y <= maxY; y++) {
                for (int z = minZ; z <= maxZ; z++) {
                    Shape3D s = shapeAt(level, new BlockPos(x, y, z), ctx);
                    if (s == null) continue;
                    out.add(new CollisionObject(id++, s, Transform3D.IDENTITY));
                }
            }
        }
        return out;
    }
}
