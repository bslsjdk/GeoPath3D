package io.geopath3d.planning;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.NeighborConsumer;
import io.geopath3d.movement.NeighborGenerator;
import io.geopath3d.movement.PlanningState;

/**
 * 26-neighborhood grid neighbor generator. Each candidate is a straight translation of one grid
 * step (optionally with vertical step up/down). The generator only proposes; the planner checks
 * continuous collision and profile constraints via MotionChecker.
 */
public final class GridNeighborGenerator implements NeighborGenerator {
    private final GridSpec grid;
    private final boolean includeVertical;
    private final boolean includeDiagonals;

    public GridNeighborGenerator(GridSpec grid, boolean includeVertical, boolean includeDiagonals) {
        if (grid == null) throw new IllegalArgumentException("grid required");
        this.grid = grid;
        this.includeVertical = includeVertical;
        this.includeDiagonals = includeDiagonals;
    }

    public GridNeighborGenerator(GridSpec grid) { this(grid, true, true); }

    public GridSpec grid() { return grid; }

    @Override
    public void generate(PlanningState current, MovementProfile profile, EnvironmentSnapshot environment, NeighborConsumer output) {
        int[] cell = grid.toCell(current.position());
        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                for (int dz = -1; dz <= 1; dz++) {
                    if (dx == 0 && dy == 0 && dz == 0) continue;
                    if (!includeVertical && dy != 0) continue;
                    if (!includeDiagonals && ((dx != 0 && dz != 0) || (dx != 0 && dy != 0) || (dz != 0 && dy != 0))) continue;
                    int nx = cell[0] + dx, ny = cell[1] + dy, nz = cell[2] + dz;
                    if (!grid.inBounds(nx, ny, nz)) continue;
                    Vector3 next = grid.toWorld(nx, ny, nz);
                    double cost = current.position().distance(next);
                    output.accept(new PlanningState(next), MotionPrimitive.translate(current.position(), next), cost);
                }
            }
        }
    }

    /** Candidate neighbor cells around an arbitrary (possibly off-grid) position, for virtual start/goal links. */
    public java.util.List<Vector3> nearbyGridPoints(Vector3 p, int radius) {
        int[] c = grid.toCell(p);
        java.util.List<Vector3> out = new java.util.ArrayList<>();
        for (int dx = -radius; dx <= radius; dx++) for (int dy = -radius; dy <= radius; dy++) for (int dz = -radius; dz <= radius; dz++) {
            int nx = c[0] + dx, ny = c[1] + dy, nz = c[2] + dz;
            if (grid.inBounds(nx, ny, nz)) out.add(grid.toWorld(nx, ny, nz));
        }
        return out;
    }
}
