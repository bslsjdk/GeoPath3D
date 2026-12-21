package io.geopath3d.movement;

/** Receives one generated neighbor with its explicit motion primitive. */
@FunctionalInterface
public interface NeighborConsumer {
    void accept(PlanningState next, MotionPrimitive primitive, double cost);
}
