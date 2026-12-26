package io.geopath3d.api.goal;

/** Precise spatial goal kinds required by the mc-ai integration contract §11 (task §7.2). */
public enum GoalType {
    WORLD_POSITION,
    BLOCK_CENTER,
    BLOCK_CORNER,
    BLOCK_EDGE,
    BLOCK_FACE,
    SURFACE_POINT,
    RELATIVE_POSITION,
    ENTITY_POSITION,
    REGION,
    CUSTOM_GEOMETRY
}
