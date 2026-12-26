package io.geopath3d.api.goal;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.PlayerState;

import java.util.Map;

/**
 * Inputs for goal resolution: immutable world snapshot, real player state, the session tick
 * (same clock used by planning/execution), optional entity observations and the movement
 * profile used for standability checks.
 */
public record GoalContext(EnvironmentSnapshot snapshot, PlayerState player, float playerYawDegrees,
                          long nowTick, Map<Long, EntityObservation> entities,
                          MovementProfile profile, double interactionReach, double eyeHeight) {

    public static final double DEFAULT_INTERACTION_REACH = 4.5;
    public static final double DEFAULT_EYE_HEIGHT = 1.62;

    public GoalContext {
        if (snapshot == null || player == null || profile == null)
            throw new IllegalArgumentException("snapshot, player and profile required");
        if (!Float.isFinite(playerYawDegrees)) throw new IllegalArgumentException("playerYawDegrees must be finite");
        if (!(interactionReach > 0) || !Double.isFinite(interactionReach))
            throw new IllegalArgumentException("interactionReach must be finite and > 0");
        if (!(eyeHeight > 0) || !Double.isFinite(eyeHeight))
            throw new IllegalArgumentException("eyeHeight must be finite and > 0");
        if (entities == null) {
            entities = Map.of();
        } else {
            for (Map.Entry<Long, EntityObservation> e : entities.entrySet()) {
                if (e.getKey() == null || e.getValue() == null)
                    throw new IllegalArgumentException("entities must not contain null keys/values");
            }
            entities = Map.copyOf(entities);
        }
    }

    public static GoalContext of(EnvironmentSnapshot snapshot, PlayerState player, float playerYawDegrees,
                                 long nowTick, MovementProfile profile) {
        return new GoalContext(snapshot, player, playerYawDegrees, nowTick, Map.of(), profile,
                DEFAULT_INTERACTION_REACH, DEFAULT_EYE_HEIGHT);
    }

    public GoalContext withEntities(Map<Long, EntityObservation> entities) {
        return new GoalContext(snapshot, player, playerYawDegrees, nowTick, entities, profile,
                interactionReach, eyeHeight);
    }

    public GoalContext withInteraction(double interactionReach, double eyeHeight) {
        return new GoalContext(snapshot, player, playerYawDegrees, nowTick, entities, profile,
                interactionReach, eyeHeight);
    }
}
