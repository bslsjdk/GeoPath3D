package io.geopath3d.trajectory;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;

/**
 * The single effective collision geometry shared by the narrow phase (TrajectoryValidator) and
 * the broad phase (swept bounds). Guarantees both use the SAME shape and clearance (PHASE-12).
 */
public final class EffectiveShape {
    private final Shape3D shape;      // narrow-phase shape (already inflated)
    private final AABB localBounds;   // conservative bounds of `shape` around its reference origin

    private EffectiveShape(Shape3D shape, AABB localBounds) {
        this.shape = shape; this.localBounds = localBounds;
    }

    /** Returns null when the shape cannot be conservatively inflated (caller -> UNSUPPORTED). */
    public static EffectiveShape of(Shape3D s, double clearance) {
        if (s == null || !Double.isFinite(clearance) || clearance < 0) return null;
        if (s instanceof Sphere sp) {
            Sphere eff = new Sphere(sp.radius() + clearance);
            return new EffectiveShape(eff, eff.worldBounds(Transform3D.IDENTITY));
        }
        if (s instanceof BoxShape) {
            // Conservative bounding sphere around the box centre, then shifted to the reference
            // origin by adding the centre offset. Always encloses the box, no false negatives.
            AABB b = s.worldBounds(Transform3D.IDENTITY);
            Vector3 ext = new Vector3((b.maxX()-b.minX())/2, (b.maxY()-b.minY())/2, (b.maxZ()-b.minZ())/2);
            Vector3 mid = new Vector3((b.minX()+b.maxX())/2, (b.minY()+b.maxY())/2, (b.minZ()+b.maxZ())/2);
            Sphere eff = new Sphere(ext.length() + mid.length() + clearance);
            return new EffectiveShape(eff, eff.worldBounds(Transform3D.IDENTITY));
        }
        return null; // CompoundShape and unknown shapes: no conservative inflation available
    }

    public Shape3D narrowShape() { return shape; }
    public AABB localBounds() { return localBounds; }
}
