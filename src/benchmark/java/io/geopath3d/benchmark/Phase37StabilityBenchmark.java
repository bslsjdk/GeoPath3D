package io.geopath3d.benchmark;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.*;
import io.geopath3d.runtime.RunningDynamicMonitor;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * PHASE-37 controlled stability / low-memory stress benchmark.
 *
 * Runs many rounds of: snapshot collect+build, entity tracker record/retain, running dynamic
 * monitor checks, action generation, coordinator submit/cancel, and recovery-session cancel.
 * Reports heap after every 50 rounds, GC count/time, thread count, tracker sizes and live
 * allocations. Run on the real phone (aarch64) and in CI; results are reported separately.
 */
public final class Phase37StabilityBenchmark {
    private static final double F = 64.0;
    private static final int ROUNDS = 400;

    private static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new java.util.LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new java.util.LinkedHashMap<>();
        long env = 1, chunkVersion = 1;
        World() {
            for (int x = -16; x <= 16; x++) for (int z = -16; z <= 16; z++) {
                blocks.put(k(x, 63, z), new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
            }
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(k(x, y, z));
            return sp != null ? sp : SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public boolean reliableChunkVersions() { return true; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static long gcCount() { long n = 0; for (GarbageCollectorMXBean b : ManagementFactory.getGarbageCollectorMXBeans()) n += Math.max(0, b.getCollectionCount()); return n; }
    private static long gcTime() { long n = 0; for (GarbageCollectorMXBean b : ManagementFactory.getGarbageCollectorMXBeans()) n += Math.max(0, b.getCollectionTime()); return n; }

    public static void main(String[] args) throws Exception {
        Path outDir = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase37-stability");
        Files.createDirectories(outDir);
        ThreadMXBean tmx = ManagementFactory.getThreadMXBean();
        if (tmx instanceof com.sun.management.ThreadMXBean t && t.isThreadAllocatedMemorySupported()
                && !t.isThreadAllocatedMemoryEnabled()) t.setThreadAllocatedMemoryEnabled(true);
        World world = new World();
        EntityMotionTracker tracker = new EntityMotionTracker(new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
        RunningDynamicMonitor monitor = new RunningDynamicMonitor(io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING);
        ExecutorService exec = Executors.newSingleThreadExecutor(r -> {
            Thread t = new Thread(r, "geopath3d-planner"); t.setDaemon(true); return t;
        });
        NavigationCoordinator coord = new NavigationCoordinator(exec);
        coord.bindWorld("world-A", "overworld");
        PlayerState start = PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false);
        Vector3 goal = new Vector3(10.5, F, 0.5);
        MovementProfile profile = MinecraftPlayerProfiles.fromState(start, MotionParameters.minecraftDefaults(),
                null, false);
        long alloc0 = tmx instanceof com.sun.management.ThreadMXBean t ? t.getCurrentThreadAllocatedBytes() : 0;
        long gc0 = gcCount(), gcT0 = gcTime();
        List<String> samples = new ArrayList<>();
        List<DynamicObstacle> obstacles = List.of(
                new ConstantVelocityObstacle(-9001L, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                        io.geopath3d.math.Transform3D.translation(new Vector3(6.5, F, 4.5)),
                        new Vector3(0.0, 0.0, -0.05), 0, 5000, 0.05));
        int maxTracked = 0, maxSamples = 0, maxThreads = 0;
        long snapshots = 0, builds = 0, monitorChecks = 0, cancelled = 0, plans = 0, failures = 0;
        long monitorNanos = 0, snapshotNanos = 0, planNanos = 0;
        for (int round = 1; round <= ROUNDS; round++) {
            // 1) snapshot collect + build cache (same collector built twice; second must be cached)
            long s0 = System.nanoTime();
            IncrementalSnapshotCollector col = new IncrementalSnapshotCollector(world, "world-A", "overworld",
                    -8, 60, -8, 12, 68, 8, 2048);
            while (!col.collectSlice(2048)) { }
            IncrementalSnapshotCollector.SnapshotResult a = col.build();
            IncrementalSnapshotCollector.SnapshotResult b = col.build();
            if (a != b) failures++;
            snapshots++; builds++;
            snapshotNanos += System.nanoTime() - s0;
            if (round % 7 == 0) col.cancel();
            // 2) tracker: 8 entities, one missing each round; history must stay bounded
            for (int e = 0; e < 8; e++) {
                long id = e == 0 ? round % 8 : e;
                double x = 2.0 + (e % 4) * 1.5, z = 3.0 + (e / 4) * 2.0;
                tracker.record(id, round, new Vector3(x, F, z), new Vector3(0.05, 0, 0));
            }
            java.util.Set<Long> keep = new java.util.HashSet<>();
            for (long e = 1; e < 8; e++) keep.add(e);
            tracker.retainOnly(keep);
            maxTracked = Math.max(maxTracked, tracker.trackedEntities());
            maxSamples = Math.max(maxSamples, tracker.totalHistorySamples());
            // 3) action generation + running dynamic monitor check (suffix bounds cache reuse)
            EnvironmentSnapshot env = a.snapshot();
            CollisionWorld cw = new CollisionWorld(env);
            var gen = new ActionGenerator(profile, cw);
            var res = gen.generate(new Vector3(0.5, F, 0.5), new Vector3(1.5, F, 0.5), false);
            if (res.ok()) {
                Action action = res.action();
                long m0 = System.nanoTime();
                for (int t = 0; t < 5; t++) {
                    monitor.check(action, t, round, round + 60, profile, obstacles);
                    monitorChecks++;
                }
                monitorNanos += System.nanoTime() - m0;
            } else failures++;
            // 4) coordinator submit + cancel every 4th round; future must complete
            long p0 = System.nanoTime();
            var fut = coord.submit(col, start, goal, 0.5,
                    SearchBudget.of(2_000_000_000L, 200_000, 2_000_000, 200_000, 200_000),
                    MotionParameters.minecraftDefaults());
            if (round % 4 == 0) { coord.cancelActive(); cancelled++; }
            var r = fut.get(10, TimeUnit.SECONDS);
            if (r.status() == NavigationCoordinator.Status.CANCELLED) cancelled++;
            plans++;
            planNanos += System.nanoTime() - p0;
            if (round % 50 == 0) {
                System.gc();
                Runtime rt = Runtime.getRuntime();
                long used = (rt.totalMemory() - rt.freeMemory()) / (1024 * 1024);
                int threads = Thread.activeCount();
                maxThreads = Math.max(maxThreads, threads);
                String line = "round=" + round + " heapUsedMB=" + used + " gcCount=" + (gcCount() - gc0)
                        + " gcMs=" + (gcTime() - gcT0) + " threads=" + threads
                        + " tracked=" + tracker.trackedEntities() + " historySamples=" + tracker.totalHistorySamples();
                System.out.println(line);
                samples.add("{\"round\":" + round + ",\"heapUsedMB\":" + used
                        + ",\"gcCount\":" + (gcCount() - gc0) + ",\"gcMs\":" + (gcTime() - gcT0)
                        + ",\"threads\":" + threads + ",\"tracked\":" + tracker.trackedEntities()
                        + ",\"historySamples\":" + tracker.totalHistorySamples() + "}");
            }
        }
        long alloc1 = tmx instanceof com.sun.management.ThreadMXBean t ? t.getCurrentThreadAllocatedBytes() : 0;
        System.gc();
        Runtime rt = Runtime.getRuntime();
        long heapEnd = (rt.totalMemory() - rt.freeMemory()) / (1024 * 1024);
        StringBuilder json = new StringBuilder();
        json.append("{\n");
        json.append("  \"rounds\": ").append(ROUNDS).append(",\n");
        json.append("  \"snapshots\": ").append(snapshots).append(",\n");
        json.append("  \"builds\": ").append(builds).append(",\n");
        json.append("  \"plans\": ").append(plans).append(",\n");
        json.append("  \"cancelled\": ").append(cancelled).append(",\n");
        json.append("  \"monitorChecks\": ").append(monitorChecks).append(",\n");
        json.append("  \"failures\": ").append(failures).append(",\n");
        json.append("  \"maxTrackedEntities\": ").append(maxTracked).append(",\n");
        json.append("  \"maxHistorySamples\": ").append(maxSamples).append(",\n");
        json.append("  \"maxThreads\": ").append(maxThreads).append(",\n");
        json.append("  \"heapUsedEndMB\": ").append(heapEnd).append(",\n");
        json.append("  \"gcCount\": ").append(gcCount() - gc0).append(",\n");
        json.append("  \"gcMs\": ").append(gcTime() - gcT0).append(",\n");
        json.append("  \"snapshotTotalMs\": ").append(snapshotNanos / 1e6).append(",\n");
        json.append("  \"monitorTotalMs\": ").append(monitorNanos / 1e6).append(",\n");
        json.append("  \"planTotalMs\": ").append(planNanos / 1e6).append(",\n");
        json.append("  \"mainThreadAllocatedMB\": ").append(alloc0 > 0 ? (alloc1 - alloc0) / (1024.0 * 1024.0) : -1).append(",\n");
        json.append("  \"samples\": [\n    ").append(String.join(",\n    ", samples)).append("\n  ]\n}");
        Files.writeString(outDir.resolve("results.json"), json.toString());
        System.out.println(json);
        exec.shutdownNow();
        exec.awaitTermination(5, TimeUnit.SECONDS);
        System.exit(failures == 0 ? 0 : 1);
    }
}
