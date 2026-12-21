package io.geopath3d.math;

/** Float vector for rendering/external boundaries only; never the default core type. */
public record Vector3f(float x, float y, float z) {
    public Vector3f {
        if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) {
            throw new IllegalArgumentException("Vector3f components must be finite");
        }
    }
    public static Vector3f fromVector3(Vector3 v) {
        return new Vector3f((float) v.x(), (float) v.y(), (float) v.z());
    }
    public Vector3 toVector3() { return new Vector3(x, y, z); }
}
