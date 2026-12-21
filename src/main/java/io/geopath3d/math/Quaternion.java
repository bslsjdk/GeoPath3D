package io.geopath3d.math;

/**
 * Immutable Hamilton quaternion (w, x, y, z), active rotation: v' = q v q^-1.
 * A zero quaternion is rejected at construction.
 */
public record Quaternion(double w, double x, double y, double z) {
    public static final Quaternion IDENTITY = new Quaternion(1, 0, 0, 0);

    public Quaternion {
        if (!Double.isFinite(w) || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            throw new IllegalArgumentException("Quaternion components must be finite");
        }
        if (w == 0 && x == 0 && y == 0 && z == 0) {
            throw new IllegalArgumentException("Zero quaternion is not a valid rotation");
        }
    }

    public static Quaternion of(double w, double x, double y, double z) { return new Quaternion(w, x, y, z); }

    public static Quaternion fromAxisAngle(Vector3 axis, double angle) {
        Vector3 u = axis.normalize(NumericTolerance.DEFAULT);
        double half = angle * 0.5;
        double s = Math.sin(half);
        return new Quaternion(Math.cos(half), u.x() * s, u.y() * s, u.z() * s);
    }

    public static Quaternion fromMatrix(Matrix3 m) {
        double trace = m.trace();
        double w, x, y, z;
        if (trace > 0) {
            double s = Math.sqrt(trace + 1.0) * 2;
            w = 0.25 * s;
            x = (m.m21() - m.m12()) / s;
            y = (m.m02() - m.m20()) / s;
            z = (m.m10() - m.m01()) / s;
        } else if (m.m00() > m.m11() && m.m00() > m.m22()) {
            double s = Math.sqrt(1.0 + m.m00() - m.m11() - m.m22()) * 2;
            w = (m.m21() - m.m12()) / s;
            x = 0.25 * s;
            y = (m.m01() + m.m10()) / s;
            z = (m.m02() + m.m20()) / s;
        } else if (m.m11() > m.m22()) {
            double s = Math.sqrt(1.0 + m.m11() - m.m00() - m.m22()) * 2;
            w = (m.m02() - m.m20()) / s;
            x = (m.m01() + m.m10()) / s;
            y = 0.25 * s;
            z = (m.m12() + m.m21()) / s;
        } else {
            double s = Math.sqrt(1.0 + m.m22() - m.m00() - m.m11()) * 2;
            w = (m.m10() - m.m01()) / s;
            x = (m.m02() + m.m20()) / s;
            y = (m.m12() + m.m21()) / s;
            z = 0.25 * s;
        }
        return new Quaternion(w, x, y, z).normalize();
    }

    public double lengthSquared() { return w * w + x * x + y * y + z * z; }
    public double length() { return Math.sqrt(lengthSquared()); }

    public Quaternion normalize() {
        double len = length();
        if (len == 0.0 || !Double.isFinite(len)) throw new ArithmeticException("Cannot normalize zero quaternion");
        return new Quaternion(w / len, x / len, y / len, z / len);
    }

    public Quaternion conjugate() { return new Quaternion(w, -x, -y, -z); }

    public Quaternion inverse() {
        double len2 = lengthSquared();
        if (len2 == 0.0) throw new ArithmeticException("Zero quaternion has no inverse");
        return new Quaternion(w / len2, -x / len2, -y / len2, -z / len2);
    }

    public Quaternion multiply(Quaternion o) {
        return new Quaternion(
                w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w);
    }

    /** Active rotation of vector v: q v q^-1, computed without building a matrix. */
    public Vector3 rotate(Vector3 v) {
        Quaternion q = normalize();
        // Quaternion vector product without constructing a (0,v) Quaternion, which would be rejected.
        double qw = q.w, qx = q.x, qy = q.y, qz = q.z;
        double vx = v.x(), vy = v.y(), vz = v.z();
        double ix = qw * vx + qy * vz - qz * vy;
        double iy = qw * vy + qz * vx - qx * vz;
        double iz = qw * vz + qx * vy - qy * vx;
        double iw = -qx * vx - qy * vy - qz * vz;
        double rx = ix * qw + iw * -qx + iy * -qz - iz * -qy;
        double ry = iy * qw + iw * -qy + iz * -qx - ix * -qz;
        double rz = iz * qw + iw * -qz + ix * -qy - iy * -qx;
        return new Vector3(rx, ry, rz);
    }

    public Matrix3 toMatrix() {
        Quaternion q = normalize();
        double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
        double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
        double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
        return new Matrix3(
                1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
                2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
                2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy));
    }

    public static Quaternion slerp(Quaternion a, Quaternion b, double t) {
        if (!Double.isFinite(t)) throw new IllegalArgumentException("t must be finite");
        Quaternion qa = a.normalize();
        Quaternion qb = b.normalize();
        double dot = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
        if (dot < 0) {
            qb = new Quaternion(-qb.w, -qb.x, -qb.y, -qb.z);
            dot = -dot;
        }
        if (dot > 0.999999) {
            return new Quaternion(
                    qa.w + (qb.w - qa.w) * t,
                    qa.x + (qb.x - qa.x) * t,
                    qa.y + (qb.y - qa.y) * t,
                    qa.z + (qb.z - qa.z) * t).normalize();
        }
        double theta = Math.acos(Math.max(-1.0, Math.min(1.0, dot)));
        double sin = Math.sin(theta);
        double wa = Math.sin((1 - t) * theta) / sin;
        double wb = Math.sin(t * theta) / sin;
        return new Quaternion(
                qa.w * wa + qb.w * wb,
                qa.x * wa + qb.x * wb,
                qa.y * wa + qb.y * wb,
                qa.z * wa + qb.z * wb).normalize();
    }

    public boolean approxEquals(Quaternion o, NumericTolerance tol) {
        return Math.abs(w - o.w) <= tol.relativeTolerance()
                && Math.abs(x - o.x) <= tol.relativeTolerance()
                && Math.abs(y - o.y) <= tol.relativeTolerance()
                && Math.abs(z - o.z) <= tol.relativeTolerance();
    }
}
