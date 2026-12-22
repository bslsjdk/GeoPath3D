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
    /**
     * PHASE-12: conservative swept bounds of a trajectory over [t0,t1], including the effective
     * agent collision shape (with clearance) and interior extrema of constant-acceleration curves.
     * Returns null when the shape cannot be conservatively bounded (caller -> UNSUPPORTED).
     */
    public static io.geopath3d.geometry.AABB sweptBoundsOf(io.geopath3d.trajectory.Trajectory traj,
            io.geopath3d.geometry.Shape3D agentShape, double clearance, double t0, double t1) {
        io.geopath3d.trajectory.EffectiveShape eff = io.geopath3d.trajectory.EffectiveShape.of(agentShape, clearance);
        if (eff == null) return null;
        io.geopath3d.geometry.AABB local = eff.localBounds();
        double minX=Double.POSITIVE_INFINITY,minY=minX,minZ=minX;
        double maxX=Double.NEGATIVE_INFINITY,maxY=maxX,maxZ=maxX;
        for (io.geopath3d.trajectory.TrajectorySegment s : traj.segments()) {
            if (!s.supported()) continue;
            double a0 = Math.max(s.t0(), t0), a1 = Math.min(s.t1(), t1);
            if (a1 < a0) continue;
            // sample endpoints + interior extremum per axis (tau* = -v0_j/a_j when inside)
            double[] ts = interiorTimes(s, a0, a1);
            for (double t : ts) {
                io.geopath3d.math.Vector3 p = s.positionAt(t);
                minX=Math.min(minX,p.x()); maxX=Math.max(maxX,p.x());
                minY=Math.min(minY,p.y()); maxY=Math.max(maxY,p.y());
                minZ=Math.min(minZ,p.z()); maxZ=Math.max(maxZ,p.z());
            }
        }
        if (minX==Double.POSITIVE_INFINITY) return new io.geopath3d.geometry.AABB(
                io.geopath3d.math.Vector3.ZERO, io.geopath3d.math.Vector3.ZERO);
        return new io.geopath3d.geometry.AABB(
                new io.geopath3d.math.Vector3(minX+local.minX(), minY+local.minY(), minZ+local.minZ()),
                new io.geopath3d.math.Vector3(maxX+local.maxX(), maxY+local.maxY(), maxZ+local.maxZ()));
    }

    /** Endpoints plus per-axis interior extremum tau*=-v0/a (clamped to [a0,a1]). */
    private static double[] interiorTimes(io.geopath3d.trajectory.TrajectorySegment s, double a0, double a1) {
        java.util.List<Double> times = new java.util.ArrayList<>();
        times.add(a0); times.add(a1);
        io.geopath3d.math.Vector3 v0 = s.v0(), acc = s.a();
        double[] vv = {v0.x(), v0.y(), v0.z()};
        double[] aa = {acc.x(), acc.y(), acc.z()};
        for (int j = 0; j < 3; j++) {
            if (Math.abs(aa[j]) > 1e-12) {
                double tauStar = -vv[j] / aa[j]; // relative to segment t0
                double tAbs = s.t0() + tauStar;
                if (tAbs > a0 && tAbs < a1) times.add(tAbs);
            }
        }
        double[] out = new double[times.size()];
        for (int i = 0; i < times.size(); i++) out[i] = times.get(i);
        return out;
    }

    private static boolean finite(io.geopath3d.geometry.AABB b) {
        return Double.isFinite(b.minX()) && Double.isFinite(b.minY()) && Double.isFinite(b.minZ())
                && Double.isFinite(b.maxX()) && Double.isFinite(b.maxY()) && Double.isFinite(b.maxZ());
    }
}
