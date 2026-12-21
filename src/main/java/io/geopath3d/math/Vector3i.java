package io.geopath3d.math;

/** Immutable integer 3D vector used for grid coordinates. */
public record Vector3i(int x, int y, int z) implements Comparable<Vector3i> {
    public static final Vector3i ZERO = new Vector3i(0, 0, 0);

    public static Vector3i of(int x, int y, int z) { return new Vector3i(x, y, z); }

    public Vector3i add(Vector3i o) { return new Vector3i(x + o.x, y + o.y, z + o.z); }
    public Vector3i subtract(Vector3i o) { return new Vector3i(x - o.x, y - o.y, z - o.z); }
    public Vector3i scale(int s) { return new Vector3i(x * s, y * s, z * s); }
    public Vector3 toVector3() { return new Vector3(x, y, z); }
    public long distanceSquared(Vector3i o) {
        long dx = (long) x - o.x, dy = (long) y - o.y, dz = (long) z - o.z;
        return dx * dx + dy * dy + dz * dz;
    }

    @Override
    public int compareTo(Vector3i o) {
        int c = Integer.compare(x, o.x);
        if (c != 0) return c;
        c = Integer.compare(y, o.y);
        return c != 0 ? c : Integer.compare(z, o.z);
    }
}
