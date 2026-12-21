package io.geopath3d.math;

/**
 * Immutable 3x3 matrix, row-major storage, column-vector convention: v' = M * v.
 * Elements are indexed [row][column].
 */
public record Matrix3(
        double m00, double m01, double m02,
        double m10, double m11, double m12,
        double m20, double m21, double m22) {

    public static final Matrix3 IDENTITY = new Matrix3(1, 0, 0, 0, 1, 0, 0, 0, 1);

    public Matrix3 {
        if (!Double.isFinite(m00) || !Double.isFinite(m01) || !Double.isFinite(m02)
                || !Double.isFinite(m10) || !Double.isFinite(m11) || !Double.isFinite(m12)
                || !Double.isFinite(m20) || !Double.isFinite(m21) || !Double.isFinite(m22)) {
            throw new IllegalArgumentException("Matrix3 elements must be finite");
        }
    }

    public static Matrix3 rows(Vector3 r0, Vector3 r1, Vector3 r2) {
        return new Matrix3(r0.x(), r0.y(), r0.z(), r1.x(), r1.y(), r1.z(), r2.x(), r2.y(), r2.z());
    }

    public static Matrix3 columns(Vector3 c0, Vector3 c1, Vector3 c2) {
        return new Matrix3(c0.x(), c1.x(), c2.x(), c0.y(), c1.y(), c2.y(), c0.z(), c1.z(), c2.z());
    }

    public static Matrix3 rotationX(double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return new Matrix3(1, 0, 0, 0, c, -s, 0, s, c);
    }

    public static Matrix3 rotationY(double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return new Matrix3(c, 0, s, 0, 1, 0, -s, 0, c);
    }

    public static Matrix3 rotationZ(double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return new Matrix3(c, -s, 0, s, c, 0, 0, 0, 1);
    }

    public static Matrix3 scale(double sx, double sy, double sz) {
        return new Matrix3(sx, 0, 0, 0, sy, 0, 0, 0, sz);
    }

    public static Matrix3 fromAxisAngle(Vector3 axis, double angle) {
        Vector3 u = axis.normalize(NumericTolerance.DEFAULT);
        double c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
        double x = u.x(), y = u.y(), z = u.z();
        return new Matrix3(
                t * x * x + c, t * x * y - s * z, t * x * z + s * y,
                t * x * y + s * z, t * y * y + c, t * y * z - s * x,
                t * x * z - s * y, t * y * z + s * x, t * z * z + c);
    }

    public Matrix3 multiply(Matrix3 o) {
        return new Matrix3(
                m00 * o.m00 + m01 * o.m10 + m02 * o.m20,
                m00 * o.m01 + m01 * o.m11 + m02 * o.m21,
                m00 * o.m02 + m01 * o.m12 + m02 * o.m22,
                m10 * o.m00 + m11 * o.m10 + m12 * o.m20,
                m10 * o.m01 + m11 * o.m11 + m12 * o.m21,
                m10 * o.m02 + m11 * o.m12 + m12 * o.m22,
                m20 * o.m00 + m21 * o.m10 + m22 * o.m20,
                m20 * o.m01 + m21 * o.m11 + m22 * o.m21,
                m20 * o.m02 + m21 * o.m12 + m22 * o.m22);
    }

    public Vector3 transform(Vector3 v) {
        return new Vector3(
                m00 * v.x() + m01 * v.y() + m02 * v.z(),
                m10 * v.x() + m11 * v.y() + m12 * v.z(),
                m20 * v.x() + m21 * v.y() + m22 * v.z());
    }

    public Vector3 column(int c) {
        return switch (c) {
            case 0 -> new Vector3(m00, m10, m20);
            case 1 -> new Vector3(m01, m11, m21);
            case 2 -> new Vector3(m02, m12, m22);
            default -> throw new IndexOutOfBoundsException("column " + c);
        };
    }

    public double determinant() {
        return m00 * (m11 * m22 - m12 * m21)
                - m01 * (m10 * m22 - m12 * m20)
                + m02 * (m10 * m21 - m11 * m20);
    }

    public double trace() { return m00 + m11 + m22; }

    public Matrix3 transpose() {
        return new Matrix3(m00, m10, m20, m01, m11, m21, m02, m12, m22);
    }

    public Matrix3 inverse() {
        double det = determinant();
        if (det == 0.0 || !Double.isFinite(det)) throw new ArithmeticException("Singular matrix");
        double inv = 1.0 / det;
        return new Matrix3(
                (m11 * m22 - m12 * m21) * inv, (m02 * m21 - m01 * m22) * inv, (m01 * m12 - m02 * m11) * inv,
                (m12 * m20 - m10 * m22) * inv, (m00 * m22 - m02 * m20) * inv, (m02 * m10 - m00 * m12) * inv,
                (m10 * m21 - m11 * m20) * inv, (m01 * m20 - m00 * m21) * inv, (m00 * m11 - m01 * m10) * inv);
    }

    public boolean isFinite() {
        return Double.isFinite(m00) && Double.isFinite(m01) && Double.isFinite(m02)
                && Double.isFinite(m10) && Double.isFinite(m11) && Double.isFinite(m12)
                && Double.isFinite(m20) && Double.isFinite(m21) && Double.isFinite(m22);
    }

    public boolean isOrthonormal(NumericTolerance tol) {
        Matrix3 mt = transpose();
        Matrix3 p = mt.multiply(this);
        double e = tol.relativeTolerance();
        double[][] v = {{p.m00, p.m01, p.m02}, {p.m10, p.m11, p.m12}, {p.m20, p.m21, p.m22}};
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                double expected = i == j ? 1.0 : 0.0;
                if (Math.abs(v[i][j] - expected) > e) return false;
            }
        }
        return true;
    }
}
