package io.geopath3d.api.goal;

/** Block face direction in the right-handed world frame (north = -Z, south = +Z). */
public enum Direction {
    UP(0, 1, 0),
    DOWN(0, -1, 0),
    NORTH(0, 0, -1),
    SOUTH(0, 0, 1),
    WEST(-1, 0, 0),
    EAST(1, 0, 0);

    private final int dx, dy, dz;

    Direction(int dx, int dy, int dz) { this.dx = dx; this.dy = dy; this.dz = dz; }

    public int dx() { return dx; }
    public int dy() { return dy; }
    public int dz() { return dz; }
    public Direction opposite() {
        return switch (this) {
            case UP -> DOWN; case DOWN -> UP; case NORTH -> SOUTH;
            case SOUTH -> NORTH; case WEST -> EAST; case EAST -> WEST;
        };
    }
}
