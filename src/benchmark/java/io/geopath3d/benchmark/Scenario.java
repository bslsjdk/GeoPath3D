package io.geopath3d.benchmark;

import io.geopath3d.environment.CollisionObject;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * A named 3D planning scenario: immutable obstacle list, world bounds, start/goal.
 * Scenarios deliberately cover different geometry features; obstacles span multiple heights.
 */
public final class Scenario {
    public enum Kind {
        EMPTY("open space - DirectPath"),
        MULTILAYER("multi-layer obstacles - true 3D detour"),
        NARROW("narrow passage"),
        COMPLEX("complex obstacle combination"),
        LARGE("large-scale search growth"),
        ENDPOINT_BLOCKED("obstacles near start and goal"),
        IRREGULAR("irregular shape combination"),
        DYNAMIC("dynamic obstacle change");

        private final String desc;
        Kind(String d) { this.desc = d; }
        public String desc() { return desc; }
    }

    private final Kind kind;
    private final List<CollisionObject> objects;
    private final AABB worldBounds;
    private final Vector3 start, goal;
    private final double resolution;
    private final long seed;

    public Scenario(Kind kind, List<CollisionObject> objects, AABB worldBounds,
                    Vector3 start, Vector3 goal, double resolution, long seed) {
        this.kind = kind;
        this.objects = List.copyOf(objects);
        this.worldBounds = worldBounds;
        this.start = start; this.goal = goal;
        this.resolution = resolution; this.seed = seed;
    }

    public Kind kind() { return kind; }
    public List<CollisionObject> objects() { return objects; }
    public AABB worldBounds() { return worldBounds; }
    public Vector3 start() { return start; }
    public Vector3 goal() { return goal; }
    public double resolution() { return resolution; }
    public long seed() { return seed; }

    /** Human-readable grid node counts for this scenario (closed-interval inclusive). */
    public int[] nodeDims() {
        int nx = (int) Math.floor((worldBounds.maxX() - worldBounds.minX()) / resolution) + 1;
        int ny = (int) Math.floor((worldBounds.maxY() - worldBounds.minY()) / resolution) + 1;
        int nz = (int) Math.floor((worldBounds.maxZ() - worldBounds.minZ()) / resolution) + 1;
        return new int[]{nx, ny, nz};
    }
    public long nodeCount() { int[] d = nodeDims(); return (long) d[0] * d[1] * d[2]; }

    private static CollisionObject box(long id, double x0, double y0, double z0,
                                       double x1, double y1, double z1) {
        return new CollisionObject(id, new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1)), Transform3D.IDENTITY);
    }

    /** Builds all 8 scenarios with deterministic seeds. */
    public static List<Scenario> buildAll(long seed) {
        List<Scenario> out = new ArrayList<>();
        // 1. empty
        out.add(new Scenario(Kind.EMPTY, List.of(), AABB.of(0, -2, 0, 32, 18, 32),
                new Vector3(1.5, 0, 1.5), new Vector3(30.5, 0, 30.5), 1.0, seed));

        // 2. multi-layer: walls at different heights + pillars, NOT all on one plane
        {
            List<CollisionObject> o = new ArrayList<>();
            long id = 1;
            for (int layer = 0; layer < 4; layer++) {
                int y = layer * 3;
                o.add(box(id++, 8, y, 2, 9, y + 2, 26));
                o.add(box(id++, 16, y, 6, 17, y + 2, 30));
            }
            for (int i = 0; i < 12; i++) o.add(box(id++, 4 + i * 2, 0, 12, 4.8 + i * 2, 2 + (i % 3), 12.8));
            out.add(new Scenario(Kind.MULTILAYER, o, AABB.of(0, -2, 0, 34, 18, 34),
                    new Vector3(1.5, 0, 1.5), new Vector3(32.5, 0, 32.5), 1.0, seed));
        }

        // 3. narrow passage: two walls with a 1.2-wide gap at different heights
        {
            List<CollisionObject> o = new ArrayList<>();
            o.add(box(1, 10, 0, 0, 11, 8, 11.4));
            o.add(box(2, 10, 0, 12.6, 11, 8, 24));
            o.add(box(3, 10, 4, 11.4, 11, 8, 12.6)); // lintel above gap? keep gap 1.2 x 4
            out.add(new Scenario(Kind.NARROW, o, AABB.of(0, -2, 0, 24, 16, 24),
                    new Vector3(2.5, 0, 12), new Vector3(20.5, 0, 12), 0.4, seed));
        }

        // 4. complex: random 3D boxes across many heights, overlap-deduplicated
        {
            List<CollisionObject> o = new ArrayList<>();
            Random rnd = new Random(seed + 4);
            long id = 1;
            for (int i = 0; i < 120; i++) {
                int x = 3 + rnd.nextInt(24), y = rnd.nextInt(6), z = 3 + rnd.nextInt(24);
                double ox = x + rnd.nextDouble() * 0.5, oz = z + rnd.nextDouble() * 0.5;
                if (Math.abs(ox - 2) < 3 && Math.abs(oz - 2) < 3) continue;
                if (Math.abs(ox - 28) < 3 && Math.abs(oz - 28) < 3) continue;
                o.add(box(id++, ox, y, oz, ox + 1, y + 1 + rnd.nextInt(3), oz + 1));
            }
            out.add(new Scenario(Kind.COMPLEX, o, AABB.of(0, -2, 0, 32, 16, 32),
                    new Vector3(1.5, 0, 1.5), new Vector3(29.5, 0, 29.5), 0.5, seed));
        }

        // 5. large: 64-unit span, 200 obstacles over many heights
        {
            List<CollisionObject> o = new ArrayList<>();
            Random rnd = new Random(seed + 5);
            long id = 1;
            for (int i = 0; i < 200; i++) {
                int x = 4 + rnd.nextInt(56), y = rnd.nextInt(8), z = 4 + rnd.nextInt(56);
                double ox = x + rnd.nextDouble() * 0.6, oz = z + rnd.nextDouble() * 0.6;
                if (Math.abs(ox - 2) < 3 && Math.abs(oz - 2) < 3) continue;
                if (Math.abs(ox - 60) < 3 && Math.abs(oz - 60) < 3) continue;
                o.add(box(id++, ox, y, oz, ox + 1, y + 2, oz + 1));
            }
            out.add(new Scenario(Kind.LARGE, o, AABB.of(0, -2, 0, 64, 20, 64),
                    new Vector3(1.5, 0, 1.5), new Vector3(61.5, 0, 61.5), 1.0, seed));
        }

        // 6. endpoints blocked: boxes adjacent to start and goal but not on them
        {
            List<CollisionObject> o = new ArrayList<>();
            o.add(box(1, 2, 0, 1, 3, 4, 3));
            o.add(box(2, 1, 0, 2, 3, 4, 3));
            o.add(box(3, 26, 0, 27, 27, 4, 29));
            o.add(box(4, 27, 0, 26, 29, 4, 27));
            out.add(new Scenario(Kind.ENDPOINT_BLOCKED, o, AABB.of(0, -2, 0, 32, 16, 32),
                    new Vector3(1.5, 0, 1.5), new Vector3(28.5, 0, 28.5), 0.5, seed));
        }

        // 7. irregular: mix of tall thin columns, wide flat slabs, floating blocks
        {
            List<CollisionObject> o = new ArrayList<>();
            long id = 1;
            for (int i = 0; i < 20; i++) o.add(box(id++, 4 + i * 1.4, 0, 6, 4.3 + i * 1.4, 10, 6.3));   // columns
            for (int i = 0; i < 8; i++) o.add(box(id++, 5, 3 + i * 1.5, 10, 15, 3.4 + i * 1.5, 14));     // slabs
            for (int i = 0; i < 10; i++) o.add(box(id++, 15 + i * 1.5, 6, 18, 16 + i * 1.5, 7, 22));     // floating
            out.add(new Scenario(Kind.IRREGULAR, o, AABB.of(0, -2, 0, 34, 18, 34),
                    new Vector3(1.5, 0, 1.5), new Vector3(30.5, 0, 30.5), 0.5, seed));
        }

        // 8. dynamic: base corridor plus a movable blocker (used by DynamicReport)
        {
            List<CollisionObject> o = new ArrayList<>();
            o.add(box(1, 8, 0, 0, 9, 6, 11));
            o.add(box(2, 8, 0, 13, 9, 6, 24));
            o.add(box(3, 8, 0, 11, 9, 6, 13)); // removable bridge blocker
            out.add(new Scenario(Kind.DYNAMIC, o, AABB.of(0, -2, 0, 24, 16, 24),
                    new Vector3(1.5, 0, 12), new Vector3(20.5, 0, 12), 0.5, seed));
        }

        return out;
    }
}
