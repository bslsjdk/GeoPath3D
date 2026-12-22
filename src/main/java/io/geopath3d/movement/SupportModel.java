package io.geopath3d.movement;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.support.BoxTopSurface;
import io.geopath3d.support.Contact;
import io.geopath3d.support.SupportSurface;
import io.geopath3d.support.SurfaceProvider;

import java.util.ArrayList;
import java.util.List;

/**
 * Geometric ground-support model. Depends only on {@link SupportSurface} abstraction, never on a
 * concrete Shape type. Supports horizontal box tops (default) and injected surfaces (slopes,
 * polygons, compound terrain) via a SurfaceProvider.
 *
 * Three concepts are kept separate:
 *  - geometric contact: surface touches the footprint within the probe band;
 *  - effective support: contact area >= threshold AND surface normal is upward enough
 *    (within maxSlope from vertical);
 *  - dynamic stability: handled by the motion-state model, not here.
 */
public final class SupportModel {
    private final CollisionWorld world;
    private final NumericTolerance tol;
    private final SurfaceProvider surfaces;
    private final double minContactArea;

    public SupportModel(CollisionWorld world) {
        this(world, world.defaultPolicy(), defaultSurfaceProvider(), 1e-9);
    }

    public SupportModel(CollisionWorld world, ContactPolicy policy) {
        this(world, policy, defaultSurfaceProvider(), 1e-9);
    }

    public SupportModel(CollisionWorld world, ContactPolicy policy, SurfaceProvider surfaces, double minContactArea) {
        if (world == null || policy == null || surfaces == null) throw new IllegalArgumentException("arguments required");
        if (minContactArea < 0) throw new IllegalArgumentException("minContactArea must be >= 0");
        this.world = world;
        this.tol = NumericTolerance.DEFAULT;
        this.surfaces = surfaces;
        this.minContactArea = minContactArea;
    }

    /**
     * Default provider: every environment object's world AABB contributes a horizontal top face.
     * PHASE-16 fix: a CompoundShape is a UNION of child boxes (stairs, fences, walls, slabs). Its
     * worldBounds() is the enclosing AABB, which invents top surfaces over empty space. We must
     * expand a compound into its child boxes and contribute each child's top face separately.
     */
    private static SurfaceProvider defaultSurfaceProvider() {
        return snapshot -> {
            List<SupportSurface> out = new ArrayList<>();
            for (CollisionObject o : snapshot.objects()) {
                collectSurfaces(o.shape(), o.transform(), out);
            }
            return out;
        };
    }

    private static void collectSurfaces(io.geopath3d.geometry.Shape3D shape,
                                        Transform3D transform, List<SupportSurface> out) {
        if (shape instanceof io.geopath3d.geometry.CompoundShape compound) {
            for (io.geopath3d.geometry.Shape3D child : compound.children()) {
                collectSurfaces(child, transform, out);
            }
            return;
        }
        AABB b = shape.worldBounds(transform);
        if (b.sizeX() > 0 && b.sizeZ() > 0) out.add(new BoxTopSurface(b));
    }

    /** Footprint horizontal extents of the collision shape in the agent local frame. */
    private static AABB footprintLocal(io.geopath3d.geometry.Shape3D shape) {
        return shape.worldBounds(Transform3D.IDENTITY);
    }

    /** Effective support: contact with enough area and an upward-compatible normal. */
    public boolean isSupported(MovementProfile profile, Vector3 position) {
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
        for (SupportSurface s : surfaces.surfaces(world.snapshot())) {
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
}
