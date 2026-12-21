package io.geopath3d.movement;

import io.geopath3d.environment.EnvironmentSnapshot;

/**
 * Generates candidate movements from a state. The planner never inspects MovementProfile
 * fields directly; all movement knowledge lives behind this interface.
 */
public interface NeighborGenerator {
    void generate(PlanningState current, MovementProfile profile, EnvironmentSnapshot environment, NeighborConsumer output);
}
