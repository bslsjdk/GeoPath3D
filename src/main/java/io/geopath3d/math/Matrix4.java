package io.geopath3d.math;

/**
 * Immutable 4x4 matrix, row-major storage, column-vector convention: v' = M * v.
 * Translation lives in the last column. Composition M1 * M2 applies M2 first.
 */
public record Matrix4(
        double m00, double m01, double m02, double m03,
        double m10, double m11, double m12, double m13,
        double m20, double m21, double m22, double m23,
        double m30, double m31, double m32, double m33) {

    public static final Matrix4 IDENTITY = new Matrix4(
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1);

    public Matrix4 {
        if (!Double.isFinite(m00) || !Double.isFinite(m01) || !Double.isFinite(m02) || !Double.isFinite(m03)
                || !Double.isFinite(m10) || !Double.isFinite(m11) || !Double.isFinite(m12) || !Double.isFinite(m13)
                || !Double.isFinite(m20) || !Double.isFinite(m21) || !Double.isFinite(m22) || !Double.isFinite(m23)
                || !Double.isFinite(m30) || !Double.isFinite(m31) || !Double.isFinite(m32) || !Double.isFinite(m33)) {
            throw new IllegalArgumentException("Matrix4 elements must be finite");
        }
    }

    public static Matrix4 translation(double tx, double ty, double tz) {
        return new Matrix4(1, 0, 0, tx, 0, 1, 0, ty, 0, 0, 1, tz, 0, 0, 0, 1);
    }

    public static Matrix4 translation(Vector3 t) { return translation(t.x(), t.y(), t.z()); }

    public static Matrix4 fromMatrix3(Matrix3 r) {
        return new Matrix4(r.m00(), r.m01(), r.m02(), 0, r.m10(), r.m11(), r.m12(), 0,
                r.m20(), r.m21(), r.m22(), 0, 0, 0, 0, 1);
    }

    public static Matrix4 fromColumns(Vector3 c0, Vector3 c1, Vector3 c2, Vector3 translation) {
        return new Matrix4(
                c0.x(), c1.x(), c2.x(), translation.x(),
                c0.y(), c1.y(), c2.y(), translation.y(),
                c0.z(), c1.z(), c2.z(), translation.z(),
                0, 0, 0, 1);
    }

    public Matrix4 multiply(Matrix4 o) {
        return new Matrix4(
                m00 * o.m00 + m01 * o.m10 + m02 * o.m20 + m03 * o.m30,
                m00 * o.m01 + m01 * o.m11 + m02 * o.m21 + m03 * o.m31,
                m00 * o.m02 + m01 * o.m12 + m02 * o.m22 + m03 * o.m32,
                m00 * o.m03 + m01 * o.m13 + m02 * o.m23 + m03 * o.m33,
                m10 * o.m00 + m11 * o.m10 + m12 * o.m20 + m13 * o.m30,
                m10 * o.m01 + m11 * o.m11 + m12 * o.m21 + m13 * o.m31,
                m10 * o.m02 + m11 * o.m12 + m12 * o.m22 + m13 * o.m32,
                m10 * o.m03 + m11 * o.m13 + m12 * o.m23 + m13 * o.m33,
                m20 * o.m00 + m21 * o.m10 + m22 * o.m20 + m23 * o.m30,
                m20 * o.m01 + m21 * o.m11 + m22 * o.m21 + m23 * o.m31,
                m20 * o.m02 + m21 * o.m12 + m22 * o.m22 + m23 * o.m32,
                m20 * o.m03 + m21 * o.m13 + m22 * o.m23 + m23 * o.m33,
                m30 * o.m00 + m31 * o.m10 + m32 * o.m20 + m33 * o.m30,
                m30 * o.m01 + m31 * o.m11 + m32 * o.m21 + m33 * o.m31,
                m30 * o.m02 + m31 * o.m12 + m32 * o.m22 + m33 * o.m32,
                m30 * o.m03 + m31 * o.m13 + m32 * o.m23 + m33 * o.m33);
    }

    /** Transforms a point (w = 1) with perspective divide; for affine matrices w stays 1. */
    public Vector3 transformPoint(Vector3 p) {
        double x = m00 * p.x() + m01 * p.y() + m02 * p.z() + m03;
        double y = m10 * p.x() + m11 * p.y() + m12 * p.z() + m13;
        double z = m20 * p.x() + m21 * p.y() + m22 * p.z() + m23;
        double w = m30 * p.x() + m31 * p.y() + m32 * p.z() + m33;
        if (w == 0.0 || !Double.isFinite(w)) throw new ArithmeticException("Point at infinity under transform");
        return new Vector3(x / w, y / w, z / w);
    }

    /** Transforms a direction (w = 0). */
    public Vector3 transformDirection(Vector3 d) {
        return new Vector3(
                m00 * d.x() + m01 * d.y() + m02 * d.z(),
                m10 * d.x() + m11 * d.y() + m12 * d.z(),
                m20 * d.x() + m21 * d.y() + m22 * d.z());
    }

    public Matrix3 linearPart() {
        return new Matrix3(m00, m01, m02, m10, m11, m12, m20, m21, m22);
    }

    public Vector3 translation() { return new Vector3(m03, m13, m23); }

    public Matrix4 transpose() {
        return new Matrix4(m00, m10, m20, m30, m01, m11, m21, m31, m02, m12, m22, m32, m03, m13, m23, m33);
    }

    public double determinant() {
        double a = m00, b = m01, c = m02, d = m03;
        double e = m10, f = m11, g = m12, h = m13;
        double i = m20, j = m21, k = m22, l = m23;
        double m = m30, n = m31, o = m32, p = m33;
        return a * (f * (k * p - l * o) - g * (j * p - l * n) + h * (j * o - k * n))
                - b * (e * (k * p - l * o) - g * (i * p - l * m) + h * (i * o - k * m))
                + c * (e * (j * p - l * n) - f * (i * p - l * m) + h * (i * n - j * m))
                - d * (e * (j * o - k * n) - f * (i * o - k * m) + g * (i * n - j * m));
    }

    public Matrix4 inverse() {
        double det = determinant();
        if (det == 0.0 || !Double.isFinite(det)) throw new ArithmeticException("Singular matrix");
        double inv = 1.0 / det;
        double[] s = new double[16];
        s[0] = m11 * (m22 * m33 - m23 * m32) - m12 * (m21 * m33 - m23 * m31) + m13 * (m21 * m32 - m22 * m31);
        s[1] = -(m01 * (m22 * m33 - m23 * m32) - m02 * (m21 * m33 - m23 * m31) + m03 * (m21 * m32 - m22 * m31));
        s[2] = m01 * (m12 * m33 - m13 * m32) - m02 * (m11 * m33 - m13 * m31) + m03 * (m11 * m32 - m12 * m31);
        s[3] = -(m01 * (m12 * m23 - m13 * m22) - m02 * (m11 * m23 - m13 * m21) + m03 * (m11 * m22 - m12 * m21));
        s[4] = -(m10 * (m22 * m33 - m23 * m32) - m12 * (m20 * m33 - m23 * m30) + m13 * (m20 * m32 - m22 * m30));
        s[5] = m00 * (m22 * m33 - m23 * m32) - m02 * (m20 * m33 - m23 * m30) + m03 * (m20 * m32 - m22 * m30);
        s[6] = -(m00 * (m12 * m33 - m13 * m32) - m02 * (m10 * m33 - m13 * m30) + m03 * (m10 * m32 - m12 * m30));
        s[7] = m00 * (m12 * m23 - m13 * m22) - m02 * (m10 * m23 - m13 * m20) + m03 * (m10 * m22 - m12 * m20);
        s[8] = m10 * (m21 * m33 - m23 * m31) - m11 * (m20 * m33 - m23 * m30) + m13 * (m20 * m31 - m21 * m30);
        s[9] = -(m00 * (m21 * m33 - m23 * m31) - m01 * (m20 * m33 - m23 * m30) + m03 * (m20 * m31 - m21 * m30));
        s[10] = m00 * (m11 * m33 - m13 * m31) - m01 * (m10 * m33 - m13 * m30) + m03 * (m10 * m31 - m11 * m30);
        s[11] = -(m00 * (m11 * m23 - m13 * m21) - m01 * (m10 * m23 - m13 * m20) + m03 * (m10 * m21 - m11 * m20));
        s[12] = -(m10 * (m21 * m32 - m22 * m31) - m11 * (m20 * m32 - m22 * m30) + m12 * (m20 * m31 - m21 * m30));
        s[13] = m00 * (m21 * m32 - m22 * m31) - m01 * (m20 * m32 - m22 * m30) + m02 * (m20 * m31 - m21 * m30);
        s[14] = -(m00 * (m11 * m32 - m12 * m31) - m01 * (m10 * m32 - m12 * m30) + m02 * (m10 * m31 - m11 * m30));
        s[15] = m00 * (m11 * m22 - m12 * m21) - m01 * (m10 * m22 - m12 * m20) + m02 * (m10 * m21 - m11 * m20);
        return new Matrix4(
                s[0] * inv, s[1] * inv, s[2] * inv, s[3] * inv,
                s[4] * inv, s[5] * inv, s[6] * inv, s[7] * inv,
                s[8] * inv, s[9] * inv, s[10] * inv, s[11] * inv,
                s[12] * inv, s[13] * inv, s[14] * inv, s[15] * inv);
    }

    public boolean isFinite() {
        double[] v = {m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30, m31, m32, m33};
        for (double d : v) if (!Double.isFinite(d)) return false;
        return true;
    }
}
