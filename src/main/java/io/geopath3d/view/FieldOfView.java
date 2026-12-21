package io.geopath3d.view;

/** Field of view in radians. All angles are radians; aspect = width/height. */
public record FieldOfView(double horizontalFov, double verticalFov, double maxDistance, double aspect) {
    public FieldOfView {
        if (!(horizontalFov > 0) || !(horizontalFov < Math.PI) || !Double.isFinite(horizontalFov)) {
            throw new IllegalArgumentException("horizontalFov must be in (0, pi)");
        }
        if (!(verticalFov > 0) || !(verticalFov < Math.PI) || !Double.isFinite(verticalFov)) {
            throw new IllegalArgumentException("verticalFov must be in (0, pi)");
        }
        if (!(maxDistance > 0) || !Double.isFinite(maxDistance)) throw new IllegalArgumentException("maxDistance must be > 0");
        if (!(aspect > 0) || !Double.isFinite(aspect)) throw new IllegalArgumentException("aspect must be > 0");
    }

    public static FieldOfView fromVertical(double verticalFov, double aspect, double maxDistance) {
        double h = 2.0 * Math.atan(Math.tan(verticalFov / 2.0) * aspect);
        return new FieldOfView(h, verticalFov, maxDistance, aspect);
    }
    public static FieldOfView fromHorizontal(double horizontalFov, double aspect, double maxDistance) {
        double v = 2.0 * Math.atan(Math.tan(horizontalFov / 2.0) / aspect);
        return new FieldOfView(horizontalFov, v, maxDistance, aspect);
    }
    public double tanHalfHorizontal() { return Math.tan(horizontalFov / 2.0); }
    public double tanHalfVertical() { return Math.tan(verticalFov / 2.0); }
}
