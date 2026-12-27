package io.geopath3d.runtime;

import io.geopath3d.math.Vector3;

/**
 * Anchored integer lattice used by the time-expanded action planners.
 *
 * Every macro action stops within the action generator's arrival tolerance of its target, so
 * the real endpoint of a walk is not exactly on a lattice point (it overshoots by a few
 * centimetres). Expanding "current endpoint + (dx,dy,dz)" would carry that error forward and it
 * accumulates with path length: after a few blocks the endpoint is more than the goal tolerance
 * away from the intended cell and the planner can never satisfy its goal test on a long flat
 * path. Instead every expansion targets a lattice point anchored at the plan start, so the
 * endpoint error stays bounded by the action tolerance and does not accumulate.
 */
final class PlanningLattice {
    private PlanningLattice() {}

    /** The lattice point one step (dx,dy,dz) away from the cell the current position is in. */
    static Vector3 neighbor(Vector3 anchor, Vector3 position, double dx, double dy, double dz) {
        double ix = Math.round(position.x() - anchor.x());
        double iy = Math.round(position.y() - anchor.y());
        double iz = Math.round(position.z() - anchor.z());
        return new Vector3(anchor.x() + ix + dx, anchor.y() + iy + dy, anchor.z() + iz + dz);
    }
}
