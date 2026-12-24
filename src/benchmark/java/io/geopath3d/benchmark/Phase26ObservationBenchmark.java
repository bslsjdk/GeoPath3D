package io.geopath3d.benchmark;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * PHASE-26 P1-5: observation system cost with entity counts 0/1/2/4/8/16.
 * Measures per-tick cost of: ROI spatial filter + 3D motion tracking + immutable observation
 * construction (the Minecraft-free part of the client observation pipeline), plus the history
 * table size and GC time. 10 warmup + 100 measured ticks per count.
 */
public final class Phase26ObservationBenchmark {
    private static final int WARMUP = 10, MEASURED = 100;
    private static final double F = 64.0;

    public static void main(String[] args) throws Exception {
        Path out = Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase26");
        Files.createDirectories(out);
        StringBuilder rep = new StringBuilder();
        rep.append("# GeoPath3D Phase-26 observation benchmark\n");
        rep.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED)
                .append(" (ticks per entity count; ROI 12x10x12 around the player)\n\n");
        rep.append("| entities | tick P50us | P95us | P99us | allocBytes/tick | historyEntities | historySamples | gcMs |\n");
        rep.append("|---|---|---|---|---|---|---|---|\n");
        for (int count : new int[]{0, 1, 2, 4, 8, 16}) {
            long[] total = new long[MEASURED];
            long allocBytes = 0, gcMs = 0;
            int histEntities = 0, histSamples = 0;
            EntityMotionTracker tracker = new EntityMotionTracker(
                    new EntityMotionTracker.Config(3, 0.05, 0.01, 0.005, 0.12, 4.0, 3.0));
            AABB roi = AABB.of(-6, F - 4, -6, 6, F + 6, 6);
            for (int i = 0; i < WARMUP + MEASURED; i++) {
                List<Vector3> positions = new ArrayList<>();
                for (int e = 0; e < count; e++) {
                    // half inside ROI (moving), half outside ROI (must be filtered cheaply)
                    double x = e % 2 == 0 ? 1.0 + e * 0.3 : 40.0 + e;
                    positions.add(new Vector3(x, F, 0.5 + 0.2 * e));
                }
                long before = allocatedBytes();
                long t0 = System.nanoTime();
                List<EntityObservation> outObs = new ArrayList<>();
                for (int e = 0; e < count; e++) {
                    Vector3 p = positions.get(e);
                    // ROI check BEFORE any history/prediction work (as the Fabric source does)
                    if (p.x() < roi.minX() || p.x() > roi.maxX() || p.z() < roi.minZ()
                            || p.z() > roi.maxZ() || p.y() < roi.minY() || p.y() > roi.maxY()) continue;
                    long id = e + 1;
                    var c = tracker.record(id, p, new Vector3(0.05, 0, 0));
                    outObs.add(EntityObservation.fromClassification(id, "zombie",
                            new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)), p, new Vector3(0.05, 0, 0),
                            i, "w", "overworld", i + 60, c));
                }
                long dt = System.nanoTime() - t0;
                long alloc = allocatedBytes() - before;
                if (i >= WARMUP) {
                    total[i - WARMUP] = dt;
                    allocBytes += alloc;
                }
                histEntities = tracker.trackedEntities();
                histSamples = tracker.totalHistorySamples();
            }
            for (var b : java.lang.management.ManagementFactory.getGarbageCollectorMXBeans())
                gcMs += b.getCollectionTime();
            rep.append(String.format("| %d | %.1f | %.1f | %.1f | %d | %d | %d | %d |%n",
                    count, pct(total, .5) / 1e3, pct(total, .95) / 1e3, pct(total, .99) / 1e3,
                    allocBytes / MEASURED, histEntities, histSamples, gcMs));
        }
        Files.writeString(out.resolve("phase26-observation-benchmark.md"), rep.toString());
        System.out.println(rep);
    }

    private static long allocatedBytes() {
        try {
            var mx = java.lang.management.ManagementFactory.getThreadMXBean();
            var m = Class.forName("com.sun.management.ThreadMXBean").getMethod("getThreadAllocatedBytes", long.class);
            return (Long) m.invoke(mx, Thread.currentThread().getId());
        } catch (Exception e) {
            return 0;
        }
    }

    private static double pct(long[] v, double q) {
        long[] a = v.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(q * (a.length - 1)))];
    }
}
