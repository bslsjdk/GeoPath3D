package io.geopath3d.collision;

/** How exact or near-exact contact is treated. ALLOW_TOUCHING is the default. */
public enum ContactPolicy {
    /** Only penetration deeper than the length tolerance counts as collision. */
    ALLOW_TOUCHING,
    /** Contact within tolerance counts as collision. */
    TOUCHING_IS_COLLISION;

    public boolean isCollision(CollisionState state) {
        return switch (this) {
            case ALLOW_TOUCHING -> state == CollisionState.PENETRATING;
            case TOUCHING_IS_COLLISION -> state == CollisionState.PENETRATING || state == CollisionState.TOUCHING;
        };
    }
}
