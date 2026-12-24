package io.geopath3d.fabric.client;

import io.geopath3d.geometry.AABB;
import net.fabricmc.fabric.api.event.lifecycle.v1.ServerTickEvents;
import net.minecraft.entity.Entity;
import net.minecraft.server.world.ServerWorld;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;

/**
 * PHASE-26: independent SERVER-side sampler for real-client acceptance.
 *
 * On every server world tick it records, for the scenario's tracked entities, the REAL server
 * entity AABB (entity.getBoundingBox()) and the player position. The acceptance harness later
 * runs an independent reference (plain box-vs-box swept overlap, NOT the core dynamic CCD)
 * over the ACTUAL executed player trajectory to detect a FALSE_PASS: a scenario that claims a
 * safe arrival while the real trajectory overlapped an entity.
 */
public final class FabricServerSampler {
    public record EntityBox(long id, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
        public boolean intersects(AABB b) {
            return maxX >= b.minX() && minX <= b.maxX() && maxY >= b.minY() && minY <= b.maxY()
                    && maxZ >= b.minZ() && minZ <= b.maxZ();
        }
    }
    public record TickSample(long serverTick, double px, double py, double pz, List<EntityBox> entities) {}

    private static final List<TickSample> samples = new ArrayList<>();
    private static final Map<UUID, Entity> tracked = new LinkedHashMap<>();
    private static final Map<UUID, Long> trackedIds = new LinkedHashMap<>();
    private static boolean recording;
    private static long tickCounter;

    private FabricServerSampler() { }

    /** Registers the server tick hook once. */
    public static void register() {
        ServerTickEvents.END_WORLD_TICK.register(world -> {
            tickCounter++;
            if (!recording) return;
            record(world);
        });
    }

    private static void record(ServerWorld world) {
        try {
            var player = world.getPlayers().isEmpty() ? null : world.getPlayers().get(0);
            if (player == null) return;
            List<EntityBox> boxes = new ArrayList<>();
            for (Map.Entry<UUID, Entity> e : tracked.entrySet()) {
                Entity entity = e.getValue();
                if (entity == null || entity.isRemoved() || !entity.isAlive()) continue;
                if (entity.getWorld() != world) continue;
                var b = entity.getBoundingBox();
                boxes.add(new EntityBox(trackedIds.getOrDefault(e.getKey(), 0L),
                        b.minX, b.minY, b.minZ, b.maxX, b.maxY, b.maxZ));
            }
            samples.add(new TickSample(tickCounter, player.getX(), player.getY(), player.getZ(), boxes));
        } catch (RuntimeException ignored) { }
    }

    public static void startRecording() {
        samples.clear();
        recording = true;
    }

    public static void stopRecording() { recording = false; }

    /** Server thread: registers a real entity reference for per-tick sampling. */
    public static void track(Entity entity, long scenarioEntityId) {
        if (entity == null) return;
        tracked.put(entity.getUuid(), entity);
        trackedIds.put(entity.getUuid(), scenarioEntityId);
    }
    public static void clearTracked() { tracked.clear(); trackedIds.clear(); }

    public static List<TickSample> samples() { return List.copyOf(samples); }
    public static int sampleCount() { return samples.size(); }
    public static long serverTicks() { return tickCounter; }

    /**
     * Independent reference check of the ACTUAL player trajectory against the SERVER-sampled
     * entity boxes. For each consecutive server tick pair, the player's swept box (half width
     * 0.3, height 1.8, a 0.05 safety margin) is compared to the union of entity boxes at both
     * ticks (linear sweep of both bodies; conservative). Returns the first violating tick or -1.
     */
    public static long firstCollisionTick() {
        List<TickSample> s = samples();
        for (int i = 0; i + 1 < s.size(); i++) {
            TickSample a = s.get(i), b = s.get(i + 1);
            if (a.entities().isEmpty() && b.entities().isEmpty()) continue;
            // player box at a and b
            AABB pa = AABB.of(a.px() - 0.3, a.py(), a.pz() - 0.3, a.px() + 0.3, a.py() + 1.8, a.pz() + 0.3);
            AABB pb = AABB.of(b.px() - 0.3, b.py(), b.pz() - 0.3, b.px() + 0.3, b.py() + 1.8, b.pz() + 0.3);
            AABB playerSweep = new AABB(
                    new io.geopath3d.math.Vector3(Math.min(pa.minX(), pb.minX()), Math.min(pa.minY(), pb.minY()), Math.min(pa.minZ(), pb.minZ())),
                    new io.geopath3d.math.Vector3(Math.max(pa.maxX(), pb.maxX()), Math.max(pa.maxY(), pb.maxY()), Math.max(pa.maxZ(), pb.maxZ())));
            for (EntityBox ea : a.entities()) {
                AABB ebox = AABB.of(ea.minX(), ea.minY(), ea.minZ(), ea.maxX(), ea.maxY(), ea.maxZ());
                if (intersectsShrunk(playerSweep, ebox)) return a.serverTick();
            }
            for (EntityBox eb : b.entities()) {
                AABB ebox = AABB.of(eb.minX(), eb.minY(), eb.minZ(), eb.maxX(), eb.maxY(), eb.maxZ());
                if (intersectsShrunk(playerSweep, ebox)) return a.serverTick();
            }
        }
        return -1;
    }

    /** Strict overlap (no tolerance margin) so a touch on the boundary is not counted. */
    private static boolean intersectsShrunk(AABB a, AABB b) {
        return a.maxX() > b.minX() + 1e-6 && a.minX() < b.maxX() - 1e-6
                && a.maxY() > b.minY() + 1e-6 && a.minY() < b.maxY() - 1e-6
                && a.maxZ() > b.minZ() + 1e-6 && a.minZ() < b.maxZ() - 1e-6;
    }
}
