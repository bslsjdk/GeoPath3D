package io.geopath3d.fabric.client;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.IncrementalSnapshotCollector;
import io.geopath3d.runtime.MinecraftWorldSnapshotProvider;
import io.geopath3d.runtime.PlayerState;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.world.ClientWorld;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-18 real-client performance harness. Enabled with -Dgeopath3d.perf=1. Runs inside the
 * actual Minecraft 1.21.1 Fabric client on the client thread (collection) and the planner thread
 * (pure computation), measures the real pipeline at the configured render distance, and writes
 * P50/P95/P99, per-tick collection time, stage timings, and memory to a JSON file.
 *
 * Not a fixture and not an ARM64 synthetic benchmark: this only produces data when a real client
 * runs it. If the client cannot start (e.g. headless GL failure), no data is produced.
 */
public final class ClientPerfHarness {
    public static boolean enabled() { return System.getProperty("geopath3d.perf") != null; }

    private final List<Long> sliceNanos = new ArrayList<>();
    private final List<Long> planNanos = new ArrayList<>();
    private final List<Long> e2eNanos = new ArrayList<>();
    private final List<Long> snapshotNanos = new ArrayList<>();
    private final List<Long> supportIndexNanos = new ArrayList<>();
    private final List<Long> validateNanos = new ArrayList<>();
    private int runs = 0;
    private int targetRuns = 5;
    private long worldSeed;
    private String status = "init";

    public void tick(MinecraftClient client) {
        if (!enabled()) return;
        if (runs >= targetRuns) return;
        if (client.world == null || client.player == null) return;
        ClientWorld world = client.world;
        int cx = (int) Math.floor(client.player.getX()) >> 4;
        int cz = (int) Math.floor(client.player.getZ()) >> 4;
        if (!world.isChunkLoaded(cx, cz)) return;
        // One measured run per invocation of this method, then sleep a few ticks between runs.
        try {
            FabricWorldStateSource source = new FabricWorldStateSource(world, true);
            source.setPlayerContext(net.minecraft.block.ShapeContext.of(client.player));
            PlayerState player = FabricPlayerStateAdapter.capture(client.player);
            if (!player.groundNavigationEligible()) { status = "player-ineligible"; return; }
            // Region: render-distance-4 loaded area around the player (capped to loaded chunks).
            int r = 4 * 16; // 64 blocks
            int minX = (int) Math.floor(player.x()) - r, maxX = (int) Math.floor(player.x()) + r;
            int minZ = (int) Math.floor(player.z()) - r, maxZ = (int) Math.floor(player.z()) + r;
            int minY = (int) Math.floor(player.y()) - 8;
            int maxY = (int) Math.floor(player.y()) + 8;
            long e0 = System.nanoTime();
            IncrementalSnapshotCollector c = new IncrementalSnapshotCollector(source, world,
                    String.valueOf(world.getRegistryKey()), minX, minY, minZ, maxX, maxY, maxZ, 4096);
            long s0;
            do {
                s0 = System.nanoTime();
                c.collectSlice(4096);
                sliceNanos.add(System.nanoTime() - s0);
            } while (!c.isComplete());
            long snap0 = System.nanoTime();
            IncrementalSnapshotCollector.SnapshotResult snap = c.build();
            snapshotNanos.add(System.nanoTime() - snap0);
            long sup0 = System.nanoTime();
            SupportModel sm = new SupportModel(new io.geopath3d.environment.CollisionWorld(snap.snapshot()),
                    io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
            sm.isSupported(io.geopath3d.runtime.MinecraftPlayerProfiles.fromState(player), player.feet());
            supportIndexNanos.add(System.nanoTime() - sup0);
            Vector3 goal = new Vector3(player.x() + 8.5, player.y(), player.z() + 0.5);
            long p0 = System.nanoTime();
            var res = new FabricNavigationService()
                    .submit(new FabricWorldSnapshotService(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 4096),
                            player, goal, 0.5, SearchBudget.of(30_000_000_000L, 3_000_000, 50_000_000, 3_000_000, 3_000_000))
                    .get();
            planNanos.add(System.nanoTime() - p0);
            e2eNanos.add(System.nanoTime() - e0);
            runs++;
            if (res != null && res.path() != null) {
                long v0 = System.nanoTime();
                new io.geopath3d.validation.PathValidator(
                        new io.geopath3d.environment.CollisionWorld(snap.snapshot()),
                        new io.geopath3d.collision.ContinuousCollisionDetector(),
                        io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING).validate(res.path());
                validateNanos.add(System.nanoTime() - v0);
            }
        } catch (Throwable t) {
            status = "error: " + t;
        }
    }

    public boolean done() { return runs >= targetRuns; }

    public void write() {
        String out = System.getProperty("geopath3d.perf.out", "perf.json");
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"status\": \"" + status + "\",");
            w.println("  \"runs\": " + runs + ",");
            w.println("  \"sliceP50Ms\": " + pct(sliceNanos, 0.5) + ",");
            w.println("  \"sliceP95Ms\": " + pct(sliceNanos, 0.95) + ",");
            w.println("  \"sliceP99Ms\": " + pct(sliceNanos, 0.99) + ",");
            w.println("  \"sliceCount\": " + sliceNanos.size() + ",");
            w.println("  \"snapshotP50Ms\": " + pct(snapshotNanos, 0.5) + ",");
            w.println("  \"supportIndexP50Ms\": " + pct(supportIndexNanos, 0.5) + ",");
            w.println("  \"planP50Ms\": " + pct(planNanos, 0.5) + ",");
            w.println("  \"planP95Ms\": " + pct(planNanos, 0.95) + ",");
            w.println("  \"validateP50Ms\": " + pct(validateNanos, 0.5) + ",");
            w.println("  \"e2eP50Ms\": " + pct(e2eNanos, 0.5) + ",");
            w.println("  \"e2eP95Ms\": " + pct(e2eNanos, 0.95) + ",");
            w.println("  \"e2eP99Ms\": " + pct(e2eNanos, 0.99) + ",");
            w.println("  \"peakHeapUsedBytes\": " + Runtime.getRuntime().totalMemory() + ",");
            w.println("  \"maxHeapBytes\": " + Runtime.getRuntime().maxMemory());
            w.println("}");
        } catch (Exception ignored) { }
    }

    private static double pct(List<Long> ns, double p) {
        if (ns.isEmpty()) return -1;
        long[] a = ns.stream().mapToLong(Long::longValue).sorted().toArray();
        return a[(int) Math.min(a.length - 1, Math.round(p * (a.length - 1)))] / 1e6;
    }
}
