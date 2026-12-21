package io.geopath3d.math;

/**
 * Immutable rigid transform: rotation (unit quaternion) + translation.
 * Applying the transform maps local point p to rotation.rotate(p) + translation.
 */
public record Transform3D(Quaternion rotation, Vector3 translation) {
    public static final Transform3D IDENTITY = new Transform3D(Quaternion.IDENTITY, Vector3.ZERO);

    public Transform3D {
        if (rotation == null || translation == null) throw new IllegalArgumentException("rotation and translation required");
        if (Math.abs(rotation.length() - 1.0) > 1e-6) {
            rotation = rotation.normalize();
        }
    }

    public static Transform3D of(Quaternion rotation, Vector3 translation) {
        return new Transform3D(rotation, translation);
    }

    public static Transform3D translation(Vector3 t) {
        return new Transform3D(Quaternion.IDENTITY, t);
    }

    public static Transform3D translation(double x, double y, double z) {
        return new Transform3D(Quaternion.IDENTITY, new Vector3(x, y, z));
    }

    public static Transform3D rotation(Quaternion q) {
        return new Transform3D(q, Vector3.ZERO);
    }

    public Vector3 transformPoint(Vector3 p) {
        return rotation.rotate(p).add(translation);
    }

    public Vector3 transformDirection(Vector3 d) {
        return rotation.rotate(d);
    }

    public Vector3 inverseTransformPoint(Vector3 p) {
        return rotation.inverse().rotate(p.subtract(translation));
    }

    public Transform3D inverse() {
        Quaternion inv = rotation.inverse();
        return new Transform3D(inv, inv.rotate(translation).negate());
    }

    /** Composition: (this * other)(p) = this(other(p)). */
    public Transform3D compose(Transform3D other) {
        return new Transform3D(rotation.multiply(other.rotation),
                rotation.rotate(other.translation).add(translation));
    }

    public Matrix4 toMatrix() {
        Matrix4 r = Matrix4.fromMatrix3(rotation.toMatrix());
        return new Matrix4(
                r.m00(), r.m01(), r.m02(), translation.x(),
                r.m10(), r.m11(), r.m12(), translation.y(),
                r.m20(), r.m21(), r.m22(), translation.z(),
                0, 0, 0, 1);
    }

    public Transform3D withTranslation(Vector3 t) { return new Transform3D(rotation, t); }
    public Transform3D withTranslation(double x, double y, double z) { return new Transform3D(rotation, new Vector3(x, y, z)); }
    public Transform3D withRotation(Quaternion q) { return new Transform3D(q, translation); }
}
