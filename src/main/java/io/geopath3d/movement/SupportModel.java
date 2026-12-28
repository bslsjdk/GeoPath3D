package io.geopath3d.movement;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.support.BoxTopSurface;
import io.geopath3d.support.Contact;
import io.geopath3d.support.SupportSurface;
import io.geopath3d.support.SurfaceProvider;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Geometric ground-support model. Depends only on {@link SupportSurface} abstraction, never on a
 * concrete Shape type. Supports horizontal box tops (default) and injected surfaces (slopes,
 * polygons, compound terrain) via a SurfaceProvider.
 *
 * PHASE-17 performance: the surface list is built ONCE per environment snapshot and published on
 * the snapshot; support queries use a spatial index over those surfaces instead of re-deriving
 * and linearly scanning every surface on every neighbor check. The original full-scan behaviour
 * is retained as {@link #isSupportedReference} for differential testing.
 *
 * Default derivation only produces surfaces for shapes that provably have a horizontal top face:
 * BoxShape and CompoundShape of boxes. Any other Shape3D (e.g. a Sphere) gets NO default surface
 * — its enclosing AABB top is not a real floor. Such shapes must be handled by an explicit
 * SurfaceProvider.
 */
public final class SupportModel {
    private final CollisionWorld world;
    private final NumericTolerance tol;
    private final SurfaceProvider surfaces;
    private final double minContactArea;
    private final boolean defaultProvider;
    /** PHASE-43: snapshot-scoped cache builders created once per model (no per-query lambda). */
    private final java.util.function.Supplier<List<SupportSurface>> surfaceBuilder;
    private final java.util.function.Supplier<SupportSurfaceIndex> indexBuilder;

    // ---- PHASE-17 statistics ----
    private static final AtomicInteger SURFACE_LIST_BUILDS = new AtomicInteger();
    private static final AtomicInteger SUPPORT_QUERIES = new AtomicInteger();
    private static final AtomicInteger CANDIDATES_EXAMINED = new AtomicInteger();
    private static final AtomicInteger INDEX_QUERIES = new AtomicInteger();

    public SupportModel(CollisionWorld world) {
        this(world, world.defaultPolicy(), defaultSurfaceProvider(), 1e-9, true);
    }

    public SupportModel(CollisionWorld world, ContactPolicy policy) {
        this(world, policy, defaultSurfaceProvider(), 1e-9, true);
    }

    public SupportModel(CollisionWorld world, ContactPolicy policy, SurfaceProvider surfaces, double minContactArea) {
        this(world, policy, surfaces, minContactArea, false);
    }

    private SupportModel(CollisionWorld world, ContactPolicy policy, SurfaceProvider surfaces,
                         double minContactArea, boolean defaultProvider) {
        if (world == null || policy == null || surfaces == null) throw new IllegalArgumentException("arguments required");
        if (minContactArea < 0) throw new IllegalArgumentException("minContactArea must be >= 0");
        this.world = world;
        this.tol = NumericTolerance.DEFAULT;
        this.surfaces = surfaces;
        this.minContactArea = minContactArea;
        this.defaultProvider = defaultProvider;
        if (defaultProvider) {
            EnvironmentSnapshot snapshot = world.snapshot();
            this.surfaceBuilder = () -> {
                SURFACE_LIST_BUILDS.incrementAndGet();
                return deriveSurfaces(snapshot);
            };
            this.indexBuilder = () -> {
                SURFACE_LIST_BUILDS.incrementAndGet();
                return SupportSurfaceIndex.build(deriveSurfaces(snapshot));
            };
        } else {
            this.surfaceBuilder = null;
            this.indexBuilder = null;
        }
    }

    /** Default provider: box tops and compound child box tops. No invented surface for other shapes. */
    private static SurfaceProvider defaultSurfaceProvider() {
        return snapshot -> deriveSurfaces(snapshot);
    }

    /** Builds support surfaces from an environment snapshot. Only provable horizontal tops. */
    public static List<SupportSurface> deriveSurfaces(EnvironmentSnapshot snapshot) {
        List<SupportSurface> out = new ArrayList<>();
        for (CollisionObject o : snapshot.objects()) collectSurfaces(o.shape(), o.transform(), out);
        return out;
    }

    private static void collectSurfaces(Shape3D shape, Transform3D transform, List<SupportSurface> out) {
        if (shape instanceof CompoundShape compound) {
            for (Shape3D child : compound.children()) collectSurfaces(child, transform, out);
            return;
        }
        if (!(shape instanceof BoxShape)) return; // no provable horizontal top -> no default surface
        AABB b = shape.worldBounds(transform);
        if (b.sizeX() > 0 && b.sizeZ() > 0) out.add(new BoxTopSurface(b));
    }

    /** Footprint horizontal extents of the collision shape in the agent local frame. */
    private static AABB footprintLocal(Shape3D shape) {
        return shape.worldBounds(Transform3D.IDENTITY);
    }

    // ---- surface cache attached to the immutable snapshot ----
    private List<SupportSurface> cachedSurfaces(EnvironmentSnapshot snapshot) {
        if (!defaultProvider) return surfaces.surfaces(snapshot);
        return snapshot.supportSurfaces(surfaceBuilder);
    }

    private SupportSurfaceIndex cachedIndex(EnvironmentSnapshot snapshot) {
        if (!defaultProvider) return null; // custom provider: no index, full scan (user semantics)
        return snapshot.supportIndex(indexBuilder);
    }

    /**
     * PHASE-38: reusable per-thread predicate for the indexed support scan. Holds the query
     * parameters of the current call so the hot path allocates no capturing lambda.
     */
    private static final class SupportProbe implements java.util.function.Predicate<SupportSurface> {
        SupportModel model;
        double minX, maxX, minZ, maxZ, footY, probe, maxSlopeCos;

        @Override public boolean test(SupportSurface s) {
            CANDIDATES_EXAMINED.incrementAndGet();
            AABB b = s.bounds();
            if (!(b.minX() <= maxX && b.maxX() >= minX
                    && b.minY() <= footY && b.maxY() >= footY - probe
                    && b.minZ() <= maxZ && b.maxZ() >= minZ)) return false;
            if (s instanceof BoxTopSurface top) {
                AABB tb = top.bounds();
                if (tb.minX() <= minX && tb.maxX() >= maxX && tb.minZ() <= minZ && tb.maxZ() >= maxZ) {
                    double gap = footY - tb.maxY();
                    double eps = model.tol.lengthEpsilon(footY);
                    if (gap <= probe + eps && gap >= -eps
                            && (maxX - minX) * (maxZ - minZ) >= model.minContactArea)
                        return true;
                }
            }
            Contact c = s.contact(minX, maxX, minZ, maxZ, footY, probe, model.tol);
            if (!c.touching()) return false;
            if (c.contactArea() < model.minContactArea) return false;
            return c.surfaceNormal() == null || c.surfaceNormal().y() >= maxSlopeCos - model.tol.angularTolerance();
        }
    }

    private static final ThreadLocal<SupportProbe> SUPPORT_PROBE = ThreadLocal.withInitial(SupportProbe::new);

    /** Effective support: contact with enough area and an upward-compatible normal. */
    public boolean isSupported(MovementProfile profile, Vector3 position) {
        return isSupported(profile, position.x(), position.y(), position.z());
    }

    /**
     * PHASE-38: primitive-coordinate variant of {@link #isSupported(MovementProfile, Vector3)};
     * same result without allocating a Vector3 per probe point.
     */
    public boolean isSupported(MovementProfile profile, double x, double y, double z) {
        if (!profile.requiresGroundSupport()) return true;
        Shape3D shape = profile.collisionShape();
        // PHASE-38: a BoxShape's local box is already the footprint in the local frame
        // (worldBounds(IDENTITY) is the same box translated by zero), so no AABB is allocated.
        AABB local = shape instanceof BoxShape boxShape ? boxShape.box() : footprintLocal(shape);
        double footY = y + local.minY();
        double probe = profile.groundSupportProbe();
        double minX = x + local.minX(), maxX = x + local.maxX();
        double minZ = z + local.minZ(), maxZ = z + local.maxZ();
        double maxSlopeCos = Math.cos(profile.maxSlopeRadians());
        SUPPORT_QUERIES.incrementAndGet();

        EnvironmentSnapshot snapshot = world.snapshot();
        SupportSurfaceIndex index = cachedIndex(snapshot);
        if (index != null) {
            INDEX_QUERIES.incrementAndGet();
            // PHASE-35/38: no candidate list, no id set and no query AABB; stop at the first
            // supported surface.
            SupportProbe p = SUPPORT_PROBE.get();
            p.model = this;
            p.minX = minX; p.maxX = maxX; p.minZ = minZ; p.maxZ = maxZ;
            p.footY = footY; p.probe = probe; p.maxSlopeCos = maxSlopeCos;
            return index.anyMatch(minX, footY - probe, minZ, maxX, footY, maxZ, p);
        }
        for (SupportSurface s : cachedSurfaces(snapshot)) {
            CANDIDATES_EXAMINED.incrementAndGet();
            AABB b = s.bounds();
            if (!(b.minX() <= maxX && b.maxX() >= minX
                    && b.minY() <= footY && b.maxY() >= footY - probe
                    && b.minZ() <= maxZ && b.maxZ() >= minZ)) continue;
            if (s instanceof BoxTopSurface top) {
                AABB tb = top.bounds();
                if (tb.minX() <= minX && tb.maxX() >= maxX && tb.minZ() <= minZ && tb.maxZ() >= maxZ) {
                    double gap = footY - tb.maxY();
                    double eps = tol.lengthEpsilon(footY);
                    if (gap <= probe + eps && gap >= -eps
                            && (maxX - minX) * (maxZ - minZ) >= minContactArea)
                        return true;
                }
            }
            Contact c = s.contact(minX, maxX, minZ, maxZ, footY, probe, tol);
            if (!c.touching()) continue;
            if (c.contactArea() < minContactArea) continue;
            if (c.surfaceNormal() != null && c.surfaceNormal().y() < maxSlopeCos - tol.angularTolerance()) continue;
            return true;
        }
        return false;
    }

    /**
     * PHASE-17 reference implementation: original full-scan behaviour (re-derives the surface list
     * from the snapshot every call, then linearly scans it). Used only for differential tests;
     * never used in the hot path.
     */
    public boolean isSupportedReference(MovementProfile profile, Vector3 position) {
        if (!profile.requiresGroundSupport()) return true;
        AABB local = footprintLocal(profile.collisionShape());
        double footY = position.y() + local.minY();
        double probe = profile.groundSupportProbe();
        double minX = position.x() + local.minX(), maxX = position.x() + local.maxX();
        double minZ = position.z() + local.minZ(), maxZ = position.z() + local.maxZ();
        double maxSlopeCos = Math.cos(profile.maxSlopeRadians());
        for (SupportSurface s : surfaces.surfaces(world.snapshot())) {
            if (!s.bounds().intersects(AABB.of(minX, footY - probe, minZ, maxX, footY, maxZ))) continue;
            Contact c = s.contact(minX, maxX, minZ, maxZ, footY, probe, tol);
            if (!c.touching()) continue;
            if (c.contactArea() < minContactArea) continue;
            if (c.surfaceNormal() != null && c.surfaceNormal().y() < maxSlopeCos - tol.angularTolerance()) continue;
            return true;
        }
        return false;
    }

    /** Geometric contact only (no area/normal filtering). */
    public boolean hasContact(MovementProfile profile, Vector3 position) {
        if (!profile.requiresGroundSupport()) return false;
        AABB local = footprintLocal(profile.collisionShape());
        double footY = position.y() + local.minY();
        double probe = profile.groundSupportProbe();
        double minX = position.x() + local.minX(), maxX = position.x() + local.maxX();
        double minZ = position.z() + local.minZ(), maxZ = position.z() + local.maxZ();
        EnvironmentSnapshot snapshot = world.snapshot();
        SupportSurfaceIndex index = cachedIndex(snapshot);
        List<SupportSurface> candidates = index != null
                ? index.query(AABB.of(minX, footY - probe, minZ, maxX, footY, maxZ))
                : cachedSurfaces(snapshot);
        for (SupportSurface s : candidates) {
            Contact c = s.contact(minX, maxX, minZ, maxZ, footY, probe, tol);
            if (c.touching()) return true;
        }
        return false;
    }

    /** Fraction of movement chunks without effective support; -1 if profile needs no support. */
    public double unsupportedFraction(MovementProfile profile, Vector3 from, Vector3 to) {
        if (!profile.requiresGroundSupport()) return -1;
        Vector3 delta = to.subtract(from);
        double horizontal = Math.hypot(delta.x(), delta.z());
        int n = 1;
        if (horizontal > profile.maxHorizontalStep()) n = Math.max(n, (int) Math.ceil(horizontal / profile.maxHorizontalStep()));
        double maxV = delta.y() >= 0 ? profile.maxUpStep() : profile.maxDownStep();
        if (maxV > 0 && Math.abs(delta.y()) > maxV) n = Math.max(n, (int) Math.ceil(Math.abs(delta.y()) / maxV));
        int unsupported = 0;
        for (int i = 0; i < n; i++) {
            Vector3 p = from.add(delta.scale((double) i / n));
            if (!isSupported(profile, p)) unsupported++;
        }
        return unsupported / (double) n;
    }

    public boolean supportAlong(MovementProfile profile, Vector3 from, Vector3 to) {
        double f = unsupportedFraction(profile, from, to);
        return f < 0 || f == 0;
    }

    public CollisionWorld world() { return world; }
    public SurfaceProvider surfaceProvider() { return surfaces; }

    // ---- PHASE-17 statistics ----
    public static void resetStats() {
        SURFACE_LIST_BUILDS.set(0); SUPPORT_QUERIES.set(0);
        CANDIDATES_EXAMINED.set(0); INDEX_QUERIES.set(0);
    }
    public static int surfaceListBuilds() { return SURFACE_LIST_BUILDS.get(); }
    public static int supportQueries() { return SUPPORT_QUERIES.get(); }
    public static int candidatesExamined() { return CANDIDATES_EXAMINED.get(); }
    public static int indexQueries() { return INDEX_QUERIES.get(); }
}
