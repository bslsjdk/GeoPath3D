package io.geopath3d.runtime;

import io.geopath3d.geometry.AABB;

/**
 * Snapshot of the real player's collision state, captured from the game side.
 * Minecraft's Entity position is the FEET (bottom-centre of the bounding box); the bounding box
 * spans x/z ±width/2 and y..y+height. We record that explicitly so no double offset is applied.
 */
public record PlayerState(
        double x, double y, double z,          // feet position (Entity.getX/getY/getZ)
        double width, double height,           // Entity.getBbWidth / getBbHeight
        double boxMinX, double boxMinY, double boxMinZ,
        double boxMaxX, double boxMaxY, double boxMaxZ,
        boolean onGround,
        boolean inWater,
        boolean inLava,
        boolean flying,
        boolean swimming,
        boolean passenger) {

    public static PlayerState ofMinecraftFeet(double x, double y, double z,
                                              double width, double height,
                                              boolean onGround, boolean inWater,
                                              boolean inLava, boolean flying,
                                              boolean swimming, boolean passenger) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z))
            throw new IllegalArgumentException("player position must be finite");
        if (!(width > 0) || !(height > 0)) throw new IllegalArgumentException("player dimensions must be positive");
        return new PlayerState(x, y, z, width, height,
                x - width / 2, y, z - width / 2,
                x + width / 2, y + height, z + width / 2,
                onGround, inWater, inLava, flying, swimming, passenger);
    }

    /** Feet reference point (local origin of the player profile). */
    public io.geopath3d.math.Vector3 feet() { return new io.geopath3d.math.Vector3(x, y, z); }

    /** Player collision box in world space. */
    public AABB box() { return AABB.of(boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ); }

    /** True if the player can be handled by the ground-walking profile this phase. */
    public boolean groundNavigationEligible() {
        return onGround && !inWater && !inLava && !flying && !swimming && !passenger;
    }
}
