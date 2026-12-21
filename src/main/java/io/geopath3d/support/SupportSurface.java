package io.geopath3d.support;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Vector3;

/**
 * A general support surface, independent of any concrete Shape3D type.
 *
 * Contract:
 *  - bounds(): broad-phase AABB; queries may return candidates but never miss a true contact.
 *  - normalAt(p): outward/upward unit surface normal at point p on the surface.
 *  - contact(footprint, footY, probe, tol): geometric contact with the agent's horizontal
 *    footprint (an axis-aligned rectangle at [minX,maxX]x[minZ,maxZ]) within a vertical probe
 *    band [footY-probe, footY+eps]. Returns contact area and surface normal.
 *
 * The supporting body is not required to be an AABB top: planar polygons, triangle meshes,
 * and compound surfaces implement this interface. SupportModel depends only on this abstraction.
 */
public interface SupportSurface {
    AABB bounds();
    Vector3 normalAt(Vector3 p, NumericTolerance tol);

    /** Surface height at (x,z), or NaN if the surface has no height there. */
    double heightAt(double x, double z);

    /** Contact between the agent footprint rectangle and this surface within the probe band. */
    Contact contact(double minX, double maxX, double minZ, double maxZ,
                    double footY, double probe, NumericTolerance tol);
}
