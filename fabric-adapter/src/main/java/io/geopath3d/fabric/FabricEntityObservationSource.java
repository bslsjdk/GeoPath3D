package io.geopath3d.fabric;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.ObservationResult;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.entity.Entity;
import net.minecraft.entity.EntityType;
import net.minecraft.entity.LivingEntity;
import net.minecraft.entity.decoration.ArmorStandEntity;
import net.minecraft.entity.vehicle.AbstractMinecartEntity;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.UUID;

/**
 * PHASE-26: reads REAL entities on the Minecraft client thread into immutable core
 * {@link EntityObservation} data.
 *
 * Phase 26 changes:
 *  - ROI is actually applied: entities are filtered spatially BEFORE any prediction/history
 *    work, so cost is bounded by the local entity count, not the world.
 *  - 3D motion classification via {@link EntityMotionTracker}: strict constant velocity needs
 *    all three velocity axes stable; bounded acceleration keeps a quadratic error envelope;
 *    jump / landing / turn / sudden acceleration / teleport / non-finite / insufficient history
 *    are UNKNOWN.
 *  - Lifecycle: removed entities and dimension changes clear their history; the history map is
 *    bounded by the current ROI entity set (retainOnly on every observation).
 *  - Explicit outcome: {@link #observeResult} returns ObservationResult with
 *    SUCCESS_WITH_ENTITIES / SUCCESS_NO_ENTITIES / NOT_INITIALIZED / FAILED / EXPIRED; an empty
 *    list is never overloaded to mean "observation failed".
 *  - Failure counters + last failure reason are exposed for diagnostics.
 *  - The revision threshold is derived from the error model: a change only bumps DynamicRevision
 *    when it exceeds the accumulated prediction error over the elapsed ticks (noise below the
 *    error envelope does not invalidate a prediction; genuine movement beyond it does).
 */
public final class FabricEntityObservationSource {
    private static boolean isNavigationRelevant(Entity e) {
        if (e == null || e.isRemoved() || !e.isAlive()) return false;
        if (e instanceof net.minecraft.client.network.ClientPlayerEntity) return false;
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
        if (e instanceof ArmorStandEntity) return false;
        return e instanceof LivingEntity || e instanceof AbstractMinecartEntity
                || e instanceof net.minecraft.entity.vehicle.BoatEntity
                || e instanceof net.minecraft.entity.mob.ShulkerEntity;
    }

    private final EntityMotionTracker tracker;
    private final int horizonTicks;
    private final Set<UUID> selfIds = new HashSet<>();
    private final Set<UUID> presentIds = new HashSet<>();
    private final Set<Long> presentLongIds = new HashSet<>();
    private final java.util.Map<Long, Long> lastSeenTick = new java.util.HashMap<>();
    private final Set<UUID> dimensionIds = new HashSet<>();
    private String lastDimension;

    private ObservationResult lastResult = ObservationResult.notInitialized();
    private int failureCount;
    private String lastFailure = "";
    private long observationCount;
    /**
     * PHASE-35: one entity snapshot per client tick. The plan submit, the start gate, the
     * running execution and the acceptance harness can all observe in the same tick, with
     * slightly different ROIs. Re-reading the world after the integrated server ticked once
     * more produced a same-tick duplicate with a different position, which the motion tracker
     * correctly flagged UNKNOWN and which made the start gate reject a plan whose shifted
     * schedule was then beyond the 20-tick UNKNOWN horizon. Every relevant entity is now
     * recorded once per tick; each call only filters that tick's snapshot by its own ROI.
     */
    private long snapshotTick = Long.MIN_VALUE;
    private String snapshotDimension;
    private List<SnapshotEntity> snapshot;

    private record SnapshotEntity(EntityObservation observation, io.geopath3d.geometry.AABB worldBox) {}

    public FabricEntityObservationSource(int minHistoryTicks, int horizonTicks, double maxErrorPerTick) {
        this(minHistoryTicks, horizonTicks, maxErrorPerTick, EntityMotionTrackerConfig.defaults(minHistoryTicks, maxErrorPerTick));
    }

    public FabricEntityObservationSource(int minHistoryTicks, int horizonTicks, double maxErrorPerTick,
                                         EntityMotionTracker.Config trackerConfig) {
        if (minHistoryTicks < 0 || horizonTicks < 1 || maxErrorPerTick < 0 || trackerConfig == null)
            throw new IllegalArgumentException("invalid observation source config");
        this.tracker = new EntityMotionTracker(trackerConfig);
        this.horizonTicks = horizonTicks;
    }

    /** Clears per-entity motion history (test scenario boundary: positions jump on arena reset). */
    public void clearMotionHistory() { tracker.clear(); }

    public void registerSelf(UUID playerId) { if (playerId != null) selfIds.add(playerId); }
    public void clearSelf() { selfIds.clear(); }

    public ObservationResult lastResult() { return lastResult; }
    public int failureCount() { return failureCount; }
    public String lastFailure() { return lastFailure; }
    public long observationCount() { return observationCount; }
    public int trackedEntities() { return tracker.trackedEntities(); }
    public int totalHistorySamples() { return tracker.totalHistorySamples(); }

    /** Legacy list API (kept for Phase 25 callers): empty on failure/missing, same as before. */
    public List<EntityObservation> observe(ClientWorld world, long nowTick, AABB regionOfInterest) {
        ObservationResult r = observeResult(world, nowTick, regionOfInterest);
        return r.observations();
    }

    /**
     * Client thread: returns the relevant entities INSIDE the ROI from this tick's snapshot.
     * Never throws: failures are captured in the ObservationResult.
     */
    public ObservationResult observeResult(ClientWorld world, long nowTick, AABB regionOfInterest) {
        observationCount++;
        try {
            if (world == null) return fail("world is null");
            if (regionOfInterest == null) return fail("region of interest is null");
            String dim = String.valueOf(world.getRegistryKey());
            if (lastDimension != null && !lastDimension.equals(dim)) {
                // dimension change: old history is meaningless in the new dimension
                tracker.clear();
                presentIds.clear();
                dimensionIds.clear();
                snapshot = null;
                snapshotTick = Long.MIN_VALUE;
            }
            lastDimension = dim;
            if (snapshot == null || nowTick != snapshotTick || !dim.equals(snapshotDimension)) {
                snapshot = buildSnapshot(world, nowTick, dim);
                snapshotTick = nowTick;
                snapshotDimension = dim;
            }
            List<EntityObservation> out = new ArrayList<>();
            for (SnapshotEntity se : snapshot)
                if (roiIntersects(regionOfInterest, se.worldBox)) out.add(se.observation);
            if (out.isEmpty()) {
                lastResult = ObservationResult.noEntities(nowTick, lastRevision());
            } else {
                lastResult = ObservationResult.withEntities(out, nowTick, lastRevision());
            }
            return lastResult;
        } catch (RuntimeException ex) {
            failureCount++;
            lastFailure = ex.getClass().getSimpleName() + ": " + ex.getMessage();
            return fail(lastFailure);
        }
    }

    /** One tracker sample per relevant entity per tick; ROI filtering happens per caller. */
    private List<SnapshotEntity> buildSnapshot(ClientWorld world, long nowTick, String dim) {
        List<SnapshotEntity> all = new ArrayList<>();
        presentIds.clear();
        presentLongIds.clear();
        for (Entity e : world.getEntities()) {
            if (!isNavigationRelevant(e)) continue;
            if (!selfIds.isEmpty() && selfIds.contains(e.getUuid())) continue;
            var box = e.getBoundingBox();
            presentIds.add(e.getUuid());
            presentLongIds.add(entityId(e));
            dimensionIds.add(e.getUuid());
            var vel = e.getVelocity();
            Vector3 centre = new Vector3(box.getCenter().x, box.minY, box.getCenter().z);
            Vector3 v = new Vector3(vel.x, vel.y, vel.z);
            BoxShape shape = new BoxShape(AABB.of(
                    -(box.getLengthX() / 2.0), 0, -(box.getLengthZ() / 2.0),
                    box.getLengthX() / 2.0, box.getLengthY(), box.getLengthZ() / 2.0));
            long id = entityId(e);
            var c = tracker.record(id, nowTick, centre, v);
            EntityObservation obs = EntityObservation.fromClassification(id, e.getType().toString(), shape,
                    centre, v, nowTick, world, dim, nowTick + horizonTicks, c);
            io.geopath3d.geometry.AABB worldBox = AABB.of(
                    box.minX, box.minY, box.minZ, box.maxX, box.maxY, box.maxZ);
            all.add(new SnapshotEntity(obs, worldBox));
        }
        // PHASE-33 lifecycle: never evict an entity's motion history merely because one
        // caller's ROI (e.g. a narrower start-gate box) excluded it while it is still alive
        // nearby — that caused spurious UNKNOWN ("insufficient history") on the next
        // planning/gate call. Drop history only for entities whose position no longer moves
        // relative to the world (removed entities disappear from world.getEntities() and
        // are aged out after horizonTicks) or that have not been seen for horizonTicks.
        for (long pid : presentLongIds) lastSeenTick.put(pid, nowTick);
        lastSeenTick.entrySet().removeIf(e -> nowTick - e.getValue() > horizonTicks);
        java.util.Set<Long> keep = new java.util.HashSet<>(presentLongIds);
        keep.addAll(lastSeenTick.keySet());
        tracker.retainOnly(keep);
        return all;
    }

    private ObservationResult fail(String reason) {
        failureCount++;
        lastFailure = reason;
        lastResult = ObservationResult.failed(reason);
        return lastResult;
    }

    /** PHASE-27: prediction horizon the source assigns to each observation. */
    public int horizonTicks() { return horizonTicks; }

    private long lastRevision() { return io.geopath3d.runtime.DynamicRevision.current(); }

    private static boolean roiIntersects(AABB roi, net.minecraft.util.math.Box box) {
        return box.maxX >= roi.minX() && box.minX <= roi.maxX()
                && box.maxY >= roi.minY() && box.minY <= roi.maxY()
                && box.maxZ >= roi.minZ() && box.minZ <= roi.maxZ();
    }

    private static boolean roiIntersects(AABB roi, AABB box) {
        return box.maxX() >= roi.minX() && box.minX() <= roi.maxX()
                && box.maxY() >= roi.minY() && box.minY() <= roi.maxY()
                && box.maxZ() >= roi.minZ() && box.minZ() <= roi.maxZ();
    }

    /** Stable per-entity id (UUID mixed to a long, never sequential per tick). */
    public static long entityId(Entity e) {
        UUID u = e.getUuid();
        return u.getMostSignificantBits() ^ Long.rotateLeft(u.getLeastSignificantBits(), 13);
    }

    /** The tracker's classification config (for tests). */
    public static final class EntityMotionTrackerConfig {
        public static EntityMotionTracker.Config defaults(int minHistory, double maxErrorPerTick) {
            // velocity jitter tolerance 0.005 blocks/tick, acceleration bound 0.12 (gravity scale),
            // max plausible speed 4 blocks/tick, teleport distance 3 blocks
            return new EntityMotionTracker.Config(Math.max(2, minHistory), 0.05, 0.01,
                    0.005, 0.12, 4.0, 3.0);
        }
    }
}
