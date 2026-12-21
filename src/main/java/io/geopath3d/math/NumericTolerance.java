package io.geopath3d.math;

/**
 * Central numeric tolerances. Length, area, volume and determinant comparisons derive
 * their own epsilon from these baselines; a single epsilon is never reused across dimensions.
 */
public final class NumericTolerance {
    public static final NumericTolerance DEFAULT = new NumericTolerance(1e-9, 1e-12, 1e-10);

    private final double absoluteLengthTolerance;
    private final double relativeTolerance;
    private final double angularTolerance;

    public NumericTolerance(double absoluteLengthTolerance, double relativeTolerance, double angularTolerance) {
        if (!(absoluteLengthTolerance >= 0) || Double.isInfinite(absoluteLengthTolerance)) {
            throw new IllegalArgumentException("absoluteLengthTolerance must be finite and >= 0");
        }
        if (!(relativeTolerance >= 0) || Double.isInfinite(relativeTolerance)) {
            throw new IllegalArgumentException("relativeTolerance must be finite and >= 0");
        }
        if (!(angularTolerance >= 0) || Double.isInfinite(angularTolerance)) {
            throw new IllegalArgumentException("angularTolerance must be finite and >= 0");
        }
        this.absoluteLengthTolerance = absoluteLengthTolerance;
        this.relativeTolerance = relativeTolerance;
        this.angularTolerance = angularTolerance;
    }

    public double absoluteLengthTolerance() { return absoluteLengthTolerance; }
    public double relativeTolerance() { return relativeTolerance; }
    public double angularTolerance() { return angularTolerance; }

    /** epsilon_l = eps_abs + eps_rel * max(|a|, |b|, scale) */
    public double lengthEpsilon(double a, double b, double scale) {
        return absoluteLengthTolerance + relativeTolerance * Math.max(Math.max(Math.abs(a), Math.abs(b)), Math.abs(scale));
    }

    /** Length epsilon for a single magnitude. */
    public double lengthEpsilon(double magnitude) {
        return absoluteLengthTolerance + relativeTolerance * Math.abs(magnitude);
    }

    public boolean lengthEquals(double a, double b, double scale) {
        return Math.abs(a - b) <= lengthEpsilon(a, b, scale);
    }

    public boolean lengthLessOrEqual(double a, double b, double scale) {
        return a <= b + lengthEpsilon(a, b, scale);
    }

    public boolean lengthLess(double a, double b, double scale) {
        return a < b - lengthEpsilon(a, b, scale);
    }

    public boolean lengthGreater(double a, double b, double scale) {
        return a > b + lengthEpsilon(a, b, scale);
    }

    public boolean lengthGreaterOrEqual(double a, double b, double scale) {
        return a >= b - lengthEpsilon(a, b, scale);
    }

    /** Area epsilon: eps_l * scale, with scale a characteristic length. */
    public double areaEpsilon(double scale) {
        return lengthEpsilon(0, 0, scale) * Math.max(1.0, Math.abs(scale));
    }

    /** Volume epsilon: eps_l * scale^2, with scale a characteristic length. */
    public double volumeEpsilon(double scale) {
        return lengthEpsilon(0, 0, scale) * Math.max(1.0, Math.abs(scale)) * Math.max(1.0, Math.abs(scale));
    }

    public boolean isZeroLength(double value, double scale) {
        return Math.abs(value) <= lengthEpsilon(0, 0, scale);
    }

    public boolean angularEquals(double a, double b) {
        return Math.abs(a - b) <= angularTolerance;
    }

    public boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
