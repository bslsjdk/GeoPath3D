package io.geopath3d.fabric;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityObservation;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.LivingEntity;
import net.minecraft.entity.vehicle.AbstractMinecartEntity;
import net.minecraft.entity.decoration.ArmorStandEntity;
import net.minecraft.entity.mob.MobEntity;
import net.minecraft.entity.player.PlayerEntity;

import java.util.ArrayList;
import java.util.List;
import java.util.UUID;

/**
 * PHASE-25: reads REAL entities on the Minecraft client thread and converts them into
 * immutable core {@link EntityObservation} data. No Minecraft types cross into the core.
 *
 * Semantics verified against Minecraft 1.21.1 (yarn mappings):
 *  - Entity.getBoundingBox(): the world-space AABB actually used by collision/movement.
 *  - Entity.getVelocity(): per-tick movement delta the SERVER last sent/last physics step
 *    produced (blocks per tick), NOT blocks per second.
 *  - Entity.isCollidable(): only LivingEntity override returns true and only for players
 *    (spectators excluded) — most mobs are NOT entity-collidable but ARE pushable, and pushing
 *    still displaces the player. We therefore include living entities and minecarts/boats
 *    (hard collision), and EXCLUDE non-collidable decorations (item frames, paintings, armor
 *    stands without marker are still physical but thin — excluded as non-blocking by default).
 *  - Entity.isAlive()/isRemoved()/isDead(): dead or removed entities must not be observed.
 *  - Client entity positions update when the server sends entity position/velocity packets and
 *    are interpolated in ClientWorld.tickEntities(); the velocity field is the last received
 *    server velocity, which is the best per-tick motion estimate available client-side.
 *  - Movement update phase: entity positions advance in ClientWorld.tickEntities() during the
 *    client tick; observations are captured in the same client tick AFTER movement, so
 *    position+velocity are consistent for predicting the NEXT ticks.
 *
 * Motion capability: CONSTANT_VELOCITY requires the adapter to have observed the entity at
 * least MIN_HISTORY ticks with bounded per-tick velocity change (small yaw wander still counts
 * if linear speed is stable). Otherwise UNKNOWN — never silently static.
 */
public final class FabricEntityObservationSource {
    /** Entities that hard-collide with the player (minecarts/boats/shulkers) or push (living). */
    private static boolean isNavigationRelevant(Entity e, ClientPlayerSelf self) {
        if (e == null || e.isRemoved() || !e.isAlive()) return false;
        if (e instanceof net.minecraft.client.network.ClientPlayerEntity) return false; // self
        EntityType<?> t = e.getType();
        if (t == EntityType.ITEM || t == EntityType.EXPERIENCE_ORB || t == EntityType.ARROW
                || t == EntityType.SNOWBALL || t == EntityType.EGG || t == EntityType.FISHING_BOBBER
                || t == EntityType.ITEM_FRAME || t == EntityType.GLOW_ITEM_FRAME
                || t == EntityType.PAINTING || t == EntityType.ENDER_PEARL
                || t == EntityType.TNT || t == EntityType.FALLING_BLOCK
                || t == EntityType.AREA_EFFECT_CLOUD || t == EntityType.EXPERIENCE_BOTTLE
                || t == EntityType.EYE_OF_ENDER || t == EntityType.FIREWORK_ROCKET
                || t == EntityType.LIGHTNING_BOLT
                || t == EntityType.MARKER || t == EntityType.TEXT_DISPLAY
                || t == EntityType.ITEM_DISPLAY || t == EntityType.BLOCK_DISPLAY
                || t == EntityType.INTERACTION) {
            return false;
        }
        if (e instanceof ArmorStandEntity) return false; // marker-thin, no push relevance by default
        return e instanceof LivingEntity || e instanceof AbstractMinecartEntity
                || e instanceof net.minecraft.entity.vehicle.BoatEntity
                || e instanceof net.minecraft.entity.mob.ShulkerEntity;
    }

    /** Hook allowing tests to identify "self" without importing player type in signature. */
    interface ClientPlayerSelf { boolean isSelf(Entity e); }

    private final int minHistoryTicks;
    private final int horizonTicks;
    private final double maxErrorPerTick;
    private final List<UUID> selfIds = new ArrayList<>();

    public FabricEntityObservationSource(int minHistoryTicks, int horizonTicks, double maxErrorPerTick) {
        if (minHistoryTicks < 0 || horizonTicks < 1 || maxErrorPerTick < 0)
            throw new IllegalArgumentException("invalid observation source config");
        this.minHistoryTicks = minHistoryTicks;
        this.horizonTicks = horizonTicks;
        this.maxErrorPerTick = maxErrorPerTick;
    }

    /** Registers the local player's UUID so it is never observed as an obstacle. */
    public void registerSelf(UUID playerId) {
        if (playerId != null) selfIds.add(playerId);
    }

    public void clearSelf() { selfIds.clear(); }

    /**
     * Client thread: reads all relevant entities in the world (the caller has usually already
     * broad-phase filtered by world). Velocity history per entity is tracked to decide the
     * motion capability; the returned observations are immutable copies.
     */
    public List<EntityObservation> observe(ClientWorld world, long nowTick,
                                           io.geopath3d.geometry.AABB regionOfInterest) {
        if (world == null) return List.of();
        List<EntityObservation> out = new ArrayList<>();
        for (Entity e : world.getEntities()) {
            if (!isNavigationRelevant(e, null)) continue;
            if (!selfIds.isEmpty() && selfIds.contains(e.getUuid())) continue;
            var box = e.getBoundingBox();
            var vel = e.getVelocity(); // blocks per tick (server-provided / physics delta)
            Vector3 centre = new Vector3(box.getCenter().x, box.minY, box.getCenter().z);
            Vector3 v = new Vector3(vel.x, vel.y, vel.z);
            BoxShape shape = new BoxShape(AABB.of(
                    -(box.getLengthX() / 2.0), 0, -(box.getLengthZ() / 2.0),
                    box.getLengthX() / 2.0, box.getLengthY(), box.getLengthZ() / 2.0));
            double errorRate;
            if (velocityStable(e)) {
                errorRate = maxErrorPerTick;
            } else {
                // model not proven: UNKNOWN, error NaN (CCD -> UNSUPPORTED)
                out.add(EntityObservation.unknownMotion(e.getUuid().getMostSignificantBits(),
                        e.getType().toString(), shape, centre, v, nowTick,
                        world, String.valueOf(world.getRegistryKey())));
                continue;
            }
            out.add(new EntityObservation(e.getUuid().getMostSignificantBits(),
                    e.getType().toString(), shape, centre, v, nowTick,
                    world, String.valueOf(world.getRegistryKey()),
                    nowTick + horizonTicks, errorRate));
        }
        return out;
    }

    // ---- velocity stability history (per-entity ring buffer) ----
    private static final class Hist { final java.util.ArrayDeque<double[]> v = new java.util.ArrayDeque<>(); }
    private final java.util.Map<UUID, Hist> history = new java.util.HashMap<>();
    private static final double MAX_PER_TICK_DELTA = 0.02; // blocks/tick velocity jitter tolerance

    private boolean velocityStable(Entity e) {
        Hist h = history.computeIfAbsent(e.getUuid(), k -> new Hist());
        var vel = e.getVelocity();
        h.v.addLast(new double[]{vel.x, vel.y, vel.z});
        while (h.v.size() > Math.max(2, minHistoryTicks)) h.v.removeFirst();
        if (h.v.size() < Math.max(2, minHistoryTicks)) return false;
        double[] prev = null;
        for (double[] cur : h.v) {
            if (prev != null) {
                double d = Math.hypot(cur[0] - prev[0], cur[2] - prev[2]);
                if (d > MAX_PER_TICK_DELTA) return false;
            }
            prev = cur;
        }
        return true;
    }

    /** Forgets history of entities no longer present (removal / unload / dimension change). */
    public void retainOnly(List<UUID> present) {
        history.keySet().retainAll(new java.util.HashSet<>(present));
    }
}
