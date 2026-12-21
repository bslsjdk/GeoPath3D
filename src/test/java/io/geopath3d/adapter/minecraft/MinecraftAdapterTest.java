package io.geopath3d.adapter.minecraft;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.geometry.*;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.PathStatus;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Minimal adapter acceptance: voxel shapes -> geometry -> environment -> DirectPath/A* -> revalidate. */
class MinecraftAdapterTest {
    private static MovementProfile player() {
        return MovementProfile.builder("player", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1.0).maxUpStep(1.0).maxDownStep(1.0).build();
    }

    /** Simulates Minecraft-style block shapes: full cube, bottom slab, fence (multi-box), air. */
    private static final class FakeBlocks implements VoxelShapeAdapter.BoxProvider {
        private final java.util.Map<String, String> kinds = new java.util.HashMap<>();
        FakeBlocks put(int x, int y, int z, String kind) { kinds.put(x + "," + y + "," + z, kind); return this; }

        @Override public List<AABB> boxes(int x, int y, int z) {
            String k = kinds.get(x + "," + y + "," + z);
            if (k == null || k.equals("air")) return List.of();
            return switch (k) {
                case "stone" -> List.of(AABB.of(x, y, z, x + 1, y + 1, z + 1));
                case "slab" -> List.of(AABB.of(x, y, z, x + 1, y + 0.5, z + 1));
                case "fence" -> List.of(
                        AABB.of(x + 0.375, y, z + 0.375, x + 0.625, y + 1.5, z + 0.625),
                        AABB.of(x + 0.25, y + 1.0, z + 0.25, x + 0.75, y + 1.25, z + 0.75));
                default -> List.of();
            };
        }
    }

    @Test void convertsRealisticShapesWithoutAssumingFullCube() {
        FakeBlocks blocks = new FakeBlocks().put(0, 0, 0, "stone").put(1, 0, 0, "slab")
                .put(2, 0, 0, "fence").put(3, 0, 0, "air");
        VoxelShapeAdapter adapter = new VoxelShapeAdapter(blocks);
        assertTrue(adapter.blockShape(0, 0, 0) instanceof BoxShape);
        assertTrue(adapter.blockShape(1, 0, 0) instanceof BoxShape);
        assertTrue(adapter.blockShape(2, 0, 0) instanceof CompoundShape); // multi-box fence
        assertNull(adapter.blockShape(3, 0, 0)); // empty
        List<io.geopath3d.environment.CollisionObject> objs = adapter.collect(0, 0, 0, 3, 0, 0);
        assertEquals(3, objs.size());
    }

    @Test void directPathSucceedsInOpenSpace() {
        FakeBlocks blocks = new FakeBlocks();
        MinecraftPathAdapter adapter = new MinecraftPathAdapter(ContactPolicy.ALLOW_TOUCHING, player(), 0.5);
        MinecraftPathAdapter.Result r = adapter.plan(blocks, AABB.of(-5, -2, -5, 20, 10, 20),
                new Vector3(0.5, 0, 0.5), new Vector3(5.5, 0, 3.5), -5, -2, -5, 20, 2, 20);
        assertEquals(PathStatus.SUCCESS, r.direct().status(), r.direct().diagnostics().toString());
        assertEquals(PathStatus.SUCCESS, r.astar().status(), r.astar().diagnostics().toString());
        assertTrue(r.revalidated());
    }

    @Test void obstacleForcesDetourAndRevalidates() {
        FakeBlocks blocks = new FakeBlocks();
        for (int y = 0; y < 3; y++) for (int z = -1; z <= 3; z++) blocks.put(3, y, z, "stone");
        MinecraftPathAdapter adapter = new MinecraftPathAdapter(ContactPolicy.ALLOW_TOUCHING, player(), 0.5);
        MinecraftPathAdapter.Result r = adapter.plan(blocks, AABB.of(-5, -2, -5, 20, 10, 20),
                new Vector3(0.5, 0, 0.5), new Vector3(7.5, 0, 0.5), -5, -2, -5, 20, 3, 20);
        assertEquals(PathStatus.NO_PATH, r.direct().status()); // direct blocked
        assertEquals(PathStatus.SUCCESS, r.astar().status(), r.astar().diagnostics().toString());
        assertTrue(r.revalidated());
        assertTrue(r.astar().path().totalLength() > 7.0);
    }
}
