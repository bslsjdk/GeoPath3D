package io.geopath3d.environment;

import io.geopath3d.dynamic.DynamicObstacle;

import java.util.List;

/**
 * Immutable temporal environment context (PHASE-10): static environment + dynamic obstacles +
 * prediction window. Dynamic obstacle list is defensively copied; revision and window are explicit.
 */
public final class TemporalEnvironmentSnapshot {
    private final EnvironmentSnapshot staticEnvironment;
    private final List<DynamicObstacle> dynamicObstacles;
    private final long revision;
    private final double validFrom, validTo;

    public TemporalEnvironmentSnapshot(EnvironmentSnapshot staticEnvironment,
                                       List<DynamicObstacle> dynamicObstacles,
                                       long revision, double validFrom, double validTo) {
        if (staticEnvironment == null || dynamicObstacles == null) throw new IllegalArgumentException("arguments required");
        if (!(validTo > validFrom) || !Double.isFinite(validFrom) || !Double.isFinite(validTo)) {
            throw new IllegalArgumentException("invalid prediction window");
        }
        // static/dynamic ID namespace: static uses CollisionObject.id; dynamic uses DynamicObstacle.id.
        // Verify no collision by checking both sets for duplicates within and across (best effort).
        java.util.HashSet<Long> ids = new java.util.HashSet<>();
        for (var o : staticEnvironment.objects()) {
            if (!ids.add(o.id())) throw new IllegalArgumentException("duplicate static obstacle id " + o.id());
        }
        for (DynamicObstacle d : dynamicObstacles) {
            if (!ids.add(d.id())) throw new IllegalArgumentException("static/dynamic id conflict " + d.id());
        }
        this.staticEnvironment = staticEnvironment;
        this.dynamicObstacles = List.copyOf(dynamicObstacles);
        this.revision = revision; this.validFrom = validFrom; this.validTo = validTo;
    }

    public EnvironmentSnapshot staticEnvironment() { return staticEnvironment; }
    public List<DynamicObstacle> dynamicObstacles() { return dynamicObstacles; }
    public long revision() { return revision; }
    public double validFrom() { return validFrom; }
    public double validTo() { return validTo; }

    /** Temporal-only broad phase (kept for compatibility). */
    public List<DynamicObstacle> candidatesOver(double t0, double t1) {
        if (t0 < validFrom || t1 > validTo) throw new IllegalArgumentException("query outside snapshot window");
        java.util.List<DynamicObstacle> out = new java.util.ArrayList<>();
        for (DynamicObstacle d : dynamicObstacles) {
            if (d.validFrom() <= t1 && d.validTo() >= t0) out.add(d);
        }
        return out;
    }

    /**
     * Spatial+temporal broad phase (PHASE-11): keeps an obstacle if its conservative bounds over
     * the window may intersect the agent's swept bounds. If boundsOver is unreliable/throws, the
     * obstacle is KEPT (never excluded) - broad phase may false-positive but must not miss.
     */
    public List<DynamicObstacle> candidatesOver(io.geopath3d.geometry.AABB sweptBounds, double t0, double t1) {
        java.util.List<DynamicObstacle> out = new java.util.ArrayList<>();
        for (DynamicObstacle d : candidatesOver(t0, t1)) {
            try {
                io.geopath3d.geometry.AABB b = d.boundsOver(t0, t1);
                if (b == null || !finite(b)) { out.add(d); continue; }
                if (b.maxX() < sweptBounds.minX() || b.minX() > sweptBounds.maxX()
                        || b.maxY() < sweptBounds.minY() || b.minY() > sweptBounds.maxY()
                        || b.maxZ() < sweptBounds.minZ() || b.minZ() > sweptBounds.maxZ()) {
                    continue; // conservatively excluded
                }
                out.add(d);
            } catch (RuntimeException ex) {
                out.add(d); // unreliable bounds -> keep
            }
        }
        return out;
    }
    private static boolean finite(io.geopath3d.geometry.AABB b) {
        return Double.isFinite(b.minX()) && Double.isFinite(b.minY()) && Double.isFinite(b.minZ())
                && Double.isFinite(b.maxX()) && Double.isFinite(b.maxY()) && Double.isFinite(b.maxZ());
    }
}
