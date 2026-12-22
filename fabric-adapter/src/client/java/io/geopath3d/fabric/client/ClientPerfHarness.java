package io.geopath3d.fabric.client;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.validation.PathValidator;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.world.ClientWorld;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-18 real-client performance harness. Enabled with -Dgeopath3d.perf=1. Runs inside the
 * actual Minecraft 1.21.1 Fabric client at the configured render distance:
 *  - client thread: incremental snapshot collection in bounded per-tick slices;
 *  - worker thread: planning and validation on the immutable snapshot;
 *  - client thread: final accept gate (not timed here).
 * Writes P50/P95/P99, per-slice collection time, stage timings and heap to a JSON file.
 *
 * Not a fixture and not an ARM64 synthetic benchmark: data only exists when a real client runs it.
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
    private final int targetRuns = 5;
    private int candidateIndex = 0;
    private int paths = 0;
    private String lastNote = "";
    private int[][] dirs = {{4,0},{-4,0},{0,4},{0,-4},{3,3},{-3,3},{3,-3},{-3,-3},{6,0},{0,6}};
    private int state = 0; // 0=idle, 1=collecting, 2=planning
    private long e0;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private PlayerState player;
    private String status = "init";
    private long peakUsed = 0;

    public void tick(MinecraftClient client) {
        if (!enabled() || state == 2) return;
        if (runs >= targetRuns) return;
        if (client.world == null || client.player == null) return;
        ClientWorld world = client.world;
        int cx = (int) Math.floor(client.player.getX()) >> 4;
        int cz = (int) Math.floor(client.player.getZ()) >> 4;
        if (!world.isChunkLoaded(cx, cz)) return;
        try {
            if (state == 0) {
                service = new FabricNavigationService();
                player = FabricPlayerStateAdapter.capture(client.player);
                if (!player.groundNavigationEligible()) { if (runs == 0) status = "player-ineligible"; return; }
                // Render distance 4 = up to 4 chunks around the player, clamped to chunks the
                // client actually has loaded (unknown chunks would be conservative blockers).
                int pcx = (int) Math.floor(player.x()) >> 4;
                int pcz = (int) Math.floor(player.z()) >> 4;
                int radius = 0;
                for (int r = 1; r <= 4; r++) {
                    boolean ok = true;
                    for (int dx = -r; dx <= r && ok; dx++)
                        for (int dz = -r; dz <= r && ok; dz++)
                            if (!world.isChunkLoaded(pcx + dx, pcz + dz)) ok = false;
                    if (!ok) break;
                    radius = r;
                }
                int minX = (pcx - radius) << 4, maxX = ((pcx + radius) << 4) + 15;
                int minZ = (pcz - radius) << 4, maxZ = ((pcz + radius) << 4) + 15;
                int minY = (int) Math.floor(player.y()) - 8;
                int maxY = (int) Math.floor(player.y()) + 8;
                collection = service.startCollection(new FabricWorldStateSource(world, true),
                        minX, minY, minZ, maxX, maxY, maxZ, 0.5, 4096, client.player);
                e0 = System.nanoTime();
                state = 1;
                return;
            }
            if (state == 1) {
                long s0 = System.nanoTime();
                boolean done = collection.collectSlice(4096);
                sliceNanos.add(System.nanoTime() - s0);
                if (!done) return;
                long snap0 = System.nanoTime();
                var built = collection.buildResult();
                snapshotNanos.add(System.nanoTime() - snap0);
                long sup0 = System.nanoTime();
                SupportModel sm = new SupportModel(new CollisionWorld(built.snapshot()), ContactPolicy.ALLOW_TOUCHING);
                sm.isSupported(MinecraftPlayerProfiles.fromState(player), player.feet());
                supportIndexNanos.add(System.nanoTime() - sup0);
                int[] d = dirs[candidateIndex % dirs.length];
                candidateIndex++;
                Vector3 goal = new Vector3(player.x() + d[0] + 0.5, player.y(), player.z() + d[1] + 0.5);
                long p0 = System.nanoTime();
                state = 2;
                service.submit(collection, player, goal, 0.5,
                        SearchBudget.of(30_000_000_000L, 3_000_000, 50_000_000, 3_000_000, 3_000_000))
                        .thenAccept(res -> client.execute(() -> {
                            planNanos.add(System.nanoTime() - p0);
                            e2eNanos.add(System.nanoTime() - e0);
                            if (res != null) lastNote = res.status() + ": " + res.note();
                            if (res != null && res.path() != null) {
                                long v0 = System.nanoTime();
                                new PathValidator(new CollisionWorld(built.snapshot()),
                                        new ContinuousCollisionDetector(), ContactPolicy.ALLOW_TOUCHING)
                                        .validate(res.path());
                                validateNanos.add(System.nanoTime() - v0);
                                paths++;
                            }
                            runs++;
                            peakUsed = Math.max(peakUsed, Runtime.getRuntime().totalMemory()
                                    - Runtime.getRuntime().freeMemory());
                            state = 0;
                        }));
            }
        } catch (Throwable t) {
            status = "error: " + t;
        }
    }

    public boolean done() { return runs >= targetRuns; }

    public void write() {
        String out = System.getProperty("geopath3d.perf.out", "perf.json");
        if (runs > 0 && !status.startsWith("error")) status = "ok";
        try (PrintWriter w = new PrintWriter(new FileWriter(out))) {
            w.println("{");
            w.println("  \"status\": \"" + status + "\",");
            w.println("  \"runs\": " + runs + ",");
            w.println("  \"paths\": " + paths + ",");
            w.println("  \"lastNote\": \"" + lastNote.replace("\\", "\\\\").replace("\"", "\\\"") + "\",");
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
            w.println("  \"peakHeapUsedBytes\": " + peakUsed + ",");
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
