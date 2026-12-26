package io.geopath3d.api.goal;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Precise spatial goal specification (contract §11 / task §7.2). Pure data, no game types.
 *
 * <p>All positions are world-space feet positions in blocks. Optional yaw is in degrees
 * (0 = +Z, clockwise) and pitch is degrees (0 = horizontal, positive = down).
 */
public sealed interface GoalSpec permits GoalSpec.WorldPosition, GoalSpec.BlockCenter,
        GoalSpec.BlockCorner, GoalSpec.BlockEdge, GoalSpec.BlockFace, GoalSpec.SurfacePoint,
        GoalSpec.RelativePosition, GoalSpec.EntityPosition, GoalSpec.RegionGoal,
        GoalSpec.CustomGeometry {

    GoalType type();

    /** Explicit desired orientation or null when the resolver should decide / not require one. */
    Float yaw();

    default Float pitch() { return null; }

    /** Absolute feet target. */
    record WorldPosition(Vector3 feet, Float yaw, Float pitch, double tolerance) implements GoalSpec {
        public WorldPosition {
            if (feet == null) throw new IllegalArgumentException("feet required");
            if (!(tolerance >= 0) || !Double.isFinite(tolerance))
                throw new IllegalArgumentException("tolerance must be finite and >= 0");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
            if (pitch != null && !Float.isFinite(pitch)) throw new IllegalArgumentException("pitch must be finite");
        }
        public WorldPosition(Vector3 feet) { this(feet, null, null, 0.0); }
        @Override public GoalType type() { return GoalType.WORLD_POSITION; }
    }

    /** Stand on the top face centre of the block cell (bx,by,bz): feet (bx+0.5, by+1, bz+0.5). */
    record BlockCenter(int x, int y, int z, Float yaw) implements GoalSpec {
        public BlockCenter { if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite"); }
        public BlockCenter(int x, int y, int z) { this(x, y, z, null); }
        @Override public GoalType type() { return GoalType.BLOCK_CENTER; }
    }

    /** A block corner. Bits of {@code corner}: bit0 = max X, bit1 = max Y, bit2 = max Z. */
    record BlockCorner(int x, int y, int z, int corner, Float yaw) implements GoalSpec {
        public BlockCorner {
            if (corner < 0 || corner > 7) throw new IllegalArgumentException("corner must be 0..7");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public BlockCorner(int x, int y, int z, int corner) { this(x, y, z, corner, null); }
        @Override public GoalType type() { return GoalType.BLOCK_CORNER; }
    }

    /**
     * A block edge. {@code axis}: 0 = X, 1 = Y, 2 = Z. {@code fixedBits} selects the min/max
     * value of the two other axes (bit0 = first remaining axis in X,Y,Z order, bit1 = second).
     * Example: axis=X, fixedBits=0b01 -> edge at y=max, z=min.
     */
    record BlockEdge(int x, int y, int z, int axis, int fixedBits, Float yaw) implements GoalSpec {
        public BlockEdge {
            if (axis < 0 || axis > 2) throw new IllegalArgumentException("axis must be 0..2");
            if (fixedBits < 0 || fixedBits > 3) throw new IllegalArgumentException("fixedBits must be 0..3");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public BlockEdge(int x, int y, int z, int axis, int fixedBits) { this(x, y, z, axis, fixedBits, null); }
        @Override public GoalType type() { return GoalType.BLOCK_EDGE; }
    }

    /** A point on a block face; u,v in [0,1] are local coordinates on that face. */
    record BlockFace(int x, int y, int z, Direction face, double u, double v) implements GoalSpec {
        public BlockFace {
            if (face == null) throw new IllegalArgumentException("face required");
            if (!(u >= 0 && u <= 1) || !(v >= 0 && v <= 1))
                throw new IllegalArgumentException("u,v must be within [0,1]");
        }
        public BlockFace(int x, int y, int z, Direction face) { this(x, y, z, face, 0.5, 0.5); }
        @Override public GoalType type() { return GoalType.BLOCK_FACE; }
        @Override public Float yaw() { return null; }
    }

    /** A surface hit point on a block face; same local coordinates as BlockFace. */
    record SurfacePoint(int x, int y, int z, Direction face, double u, double v) implements GoalSpec {
        public SurfacePoint {
            if (face == null) throw new IllegalArgumentException("face required");
            if (!(u >= 0 && u <= 1) || !(v >= 0 && v <= 1))
                throw new IllegalArgumentException("u,v must be within [0,1]");
        }
        public SurfacePoint(int x, int y, int z, Direction face) { this(x, y, z, face, 0.5, 0.5); }
        @Override public GoalType type() { return GoalType.SURFACE_POINT; }
        @Override public Float yaw() { return null; }
    }

    /**
     * Position relative to the player at resolution time. {@code dx} is right (strafe),
     * {@code dy} is up, {@code dz} is forward. With {@code localToYaw=false} the offsets are
     * world axes (x,y,z).
     */
    record RelativePosition(double dx, double dy, double dz, boolean localToYaw, Float yaw) implements GoalSpec {
        public RelativePosition {
            if (!Double.isFinite(dx) || !Double.isFinite(dy) || !Double.isFinite(dz))
                throw new IllegalArgumentException("offsets must be finite");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public RelativePosition(double dx, double dy, double dz, boolean localToYaw) {
            this(dx, dy, dz, localToYaw, null);
        }
        @Override public GoalType type() { return GoalType.RELATIVE_POSITION; }
    }

    /** A position at {@code safeDistance} from an observed entity. */
    record EntityPosition(long entityId, double safeDistance, Float yaw) implements GoalSpec {
        public EntityPosition {
            if (!(safeDistance > 0) || !Double.isFinite(safeDistance))
                throw new IllegalArgumentException("safeDistance must be finite and > 0");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public EntityPosition(long entityId, double safeDistance) { this(entityId, safeDistance, null); }
        @Override public GoalType type() { return GoalType.ENTITY_POSITION; }
    }

    /** Any standable feet position inside the region AABB. */
    record RegionGoal(AABB region, Float yaw) implements GoalSpec {
        public RegionGoal {
            if (region == null) throw new IllegalArgumentException("region required");
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public RegionGoal(AABB region) { this(region, null); }
        @Override public GoalType type() { return GoalType.REGION; }
    }

    /**
     * Caller-provided target points (point, segment samples, XZ polygon vertices or AABB
     * samples); each point is resolved to a nearby standable feet position.
     */
    record CustomGeometry(List<Vector3> points, Float yaw) implements GoalSpec {
        public CustomGeometry {
            if (points == null || points.isEmpty())
                throw new IllegalArgumentException("points required");
            for (Vector3 p : points) if (p == null) throw new IllegalArgumentException("points must not contain null");
            points = List.copyOf(points);
            if (yaw != null && !Float.isFinite(yaw)) throw new IllegalArgumentException("yaw must be finite");
        }
        public CustomGeometry(List<Vector3> points) { this(points, null); }
        @Override public GoalType type() { return GoalType.CUSTOM_GEOMETRY; }
    }
}
