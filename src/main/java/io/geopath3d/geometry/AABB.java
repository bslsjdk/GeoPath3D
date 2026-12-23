package io.geopath3d.geometry;

import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/** Immutable axis-aligned bounding box. Rejects non-finite values and min > max. Zero size is allowed. */
public final class AABB {
    private final Vector3 min;
    private final Vector3 max;

    public AABB(Vector3 min, Vector3 max) {
        if (min == null || max == null) throw new IllegalArgumentException("AABB bounds required");
        if (min.x() > max.x() || min.y() > max.y() || min.z() > max.z()) {
            throw new IllegalArgumentException("AABB min must not exceed max");
        }
        this.min = min;
        this.max = max;
    }

    public static AABB of(double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
        return new AABB(new Vector3(minX, minY, minZ), new Vector3(maxX, maxY, maxZ));
    }

    public static AABB fromCenter(Vector3 center, Vector3 halfExtents) {
        if (halfExtents.x() < 0 || halfExtents.y() < 0 || halfExtents.z() < 0) {
            throw new IllegalArgumentException("half extents must be non-negative");
        }
        return new AABB(center.subtract(halfExtents), center.add(halfExtents));
    }

    public Vector3 min() { return min; }
    public Vector3 max() { return max; }
    public Vector3 center() { return min.lerp(max, 0.5); }
    public Vector3 size() { return max.subtract(min); }
    public Vector3 halfExtents() { return size().scale(0.5); }
    public double minX() { return min.x(); } public double minY() { return min.y(); } public double minZ() { return min.z(); }
    public double maxX() { return max.x(); } public double maxY() { return max.y(); } public double maxZ() { return max.z(); }
    public double sizeX() { return max.x() - min.x(); } public double sizeY() { return max.y() - min.y(); } public double sizeZ() { return max.z() - min.z(); }

    public boolean isEmptyVolume() { return sizeX() == 0 && sizeY() == 0 && sizeZ() == 0; }

    public boolean contains(Vector3 p) {
        return p.x() >= min.x() && p.x() <= max.x()
                && p.y() >= min.y() && p.y() <= max.y()
                && p.z() >= min.z() && p.z() <= max.z();
    }

    public boolean contains(AABB o) {
        return o.min.x() >= min.x() && o.max.x() <= max.x()
                && o.min.y() >= min.y() && o.max.y() <= max.y()
                && o.min.z() >= min.z() && o.max.z() <= max.z();
    }

    public boolean intersects(AABB o) {
        return min.x() <= o.max.x() && max.x() >= o.min.x()
                && min.y() <= o.max.y() && max.y() >= o.min.y()
                && min.z() <= o.max.z() && max.z() >= o.min.z();
    }

    public boolean intersectsOpen(AABB o) {
        return min.x() < o.max.x() && max.x() > o.min.x()
                && min.y() < o.max.y() && max.y() > o.min.y()
                && min.z() < o.max.z() && max.z() > o.min.z();
    }

    public AABB union(AABB o) {
        return new AABB(
                new Vector3(Math.min(min.x(), o.min.x()), Math.min(min.y(), o.min.y()), Math.min(min.z(), o.min.z())),
                new Vector3(Math.max(max.x(), o.max.x()), Math.max(max.y(), o.max.y()), Math.max(max.z(), o.max.z())));
    }

    public AABB intersect(AABB o) {
        double nx = Math.max(min.x(), o.min.x()), ny = Math.max(min.y(), o.min.y()), nz = Math.max(min.z(), o.min.z());
        double xx = Math.min(max.x(), o.max.x()), xy = Math.min(max.y(), o.max.y()), xz = Math.min(max.z(), o.max.z());
        if (nx > xx || ny > xy || nz > xz) return null;
        return new AABB(new Vector3(nx, ny, nz), new Vector3(xx, xy, xz));
    }

    public AABB translate(Vector3 t) { return new AABB(min.add(t), max.add(t)); }
    public AABB translate(double dx, double dy, double dz) { return new AABB(min.add(dx, dy, dz), max.add(dx, dy, dz)); }

    /** Stretch the box by a signed vector (min -= negative, max += positive), like vanilla Box.stretch. */
    public AABB stretch(double dx, double dy, double dz) {
        double minX = dx < 0 ? minX() + dx : minX(), maxX = dx > 0 ? maxX() + dx : maxX();
        double minY = dy < 0 ? minY() + dy : minY(), maxY = dy > 0 ? maxY() + dy : maxY();
        double minZ = dz < 0 ? minZ() + dz : minZ(), maxZ = dz > 0 ? maxZ() + dz : maxZ();
        return AABB.of(minX, minY, minZ, maxX, maxY, maxZ);
    }

    public AABB stretch(Vector3 v) { return stretch(v.x(), v.y(), v.z()); }

    public AABB expand(double amount) {
        if (amount < 0) throw new IllegalArgumentException("expand amount must be >= 0");
        return new AABB(min.subtract(new Vector3(amount, amount, amount)), max.add(new Vector3(amount, amount, amount)));
    }

    public AABB expand(Vector3 v) {
        if (v.x() < 0 || v.y() < 0 || v.z() < 0) throw new IllegalArgumentException("expand vector must be non-negative");
        return new AABB(min.subtract(v), max.add(v));
    }

    public AABB shrink(double amount) {
        if (amount < 0) throw new IllegalArgumentException("shrink amount must be >= 0");
        Vector3 v = new Vector3(amount, amount, amount);
        if (min.add(v).x() > max.subtract(v).x() || min.add(v).y() > max.subtract(v).y() || min.add(v).z() > max.subtract(v).z()) {
            throw new IllegalArgumentException("shrink larger than half size");
        }
        return new AABB(min.add(v), max.subtract(v));
    }

    public Vector3 closestPoint(Vector3 p) {
        return new Vector3(clamp(p.x(), min.x(), max.x()), clamp(p.y(), min.y(), max.y()), clamp(p.z(), min.z(), max.z()));
    }

    public double distanceToPoint(Vector3 p) { return closestPoint(p).distance(p); }
    public double distanceSquaredToPoint(Vector3 p) { return closestPoint(p).distanceSquared(p); }

    /** Signed distance: negative inside (to nearest face), positive outside, 0 on surface. */
    public double signedDistance(Vector3 p) {
        double dx = Math.max(min.x() - p.x(), p.x() - max.x());
        double dy = Math.max(min.y() - p.y(), p.y() - max.y());
        double dz = Math.max(min.z() - p.z(), p.z() - max.z());
        double ox = Math.max(dx, 0), oy = Math.max(dy, 0), oz = Math.max(dz, 0);
        double outside = Math.sqrt(ox * ox + oy * oy + oz * oz);
        if (outside > 0) return outside;
        return Math.max(dx, Math.max(dy, dz));
    }

    /** Surface distance between two boxes (0 if intersecting or touching). */
    public double distanceTo(AABB o) {
        double dx = Math.max(0, Math.max(min.x() - o.max.x(), o.min.x() - max.x()));
        double dy = Math.max(0, Math.max(min.y() - o.max.y(), o.min.y() - max.y()));
        double dz = Math.max(0, Math.max(min.z() - o.max.z(), o.min.z() - max.z()));
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    public double volume() { return sizeX() * sizeY() * sizeZ(); }
    public double surfaceArea() { return 2 * (sizeX() * sizeY() + sizeY() * sizeZ() + sizeZ() * sizeX()); }

    /** Ray/segment query: returns entry parameter t in [0,1] or null if no intersection. */
    public Double segmentIntersection(Vector3 from, Vector3 to) {
        Vector3 d = to.subtract(from);
        double tmin = 0.0, tmax = 1.0;
        double[] f = {from.x(), from.y(), from.z()};
        double[] dir = {d.x(), d.y(), d.z()};
        double[] lo = {min.x(), min.y(), min.z()};
        double[] hi = {max.x(), max.y(), max.z()};
        for (int i = 0; i < 3; i++) {
            if (Math.abs(dir[i]) < 1e-300) {
                if (f[i] < lo[i] || f[i] > hi[i]) return null;
            } else {
                double t1 = (lo[i] - f[i]) / dir[i];
                double t2 = (hi[i] - f[i]) / dir[i];
                if (t1 > t2) { double tmp = t1; t1 = t2; t2 = tmp; }
                tmin = Math.max(tmin, t1);
                tmax = Math.min(tmax, t2);
                if (tmin > tmax) return null;
            }
        }
        return tmin;
    }

    public boolean approxEquals(AABB o, NumericTolerance tol) {
        return min.approxEquals(o.min, tol) && max.approxEquals(o.max, tol);
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    @Override public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof AABB other)) return false;
        return min.equals(other.min) && max.equals(other.max);
    }

    @Override public int hashCode() { return 31 * min.hashCode() + max.hashCode(); }

    @Override public String toString() { return "AABB[" + min + " -> " + max + "]"; }
}
