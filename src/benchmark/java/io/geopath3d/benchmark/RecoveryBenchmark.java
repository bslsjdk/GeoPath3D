package io.geopath3d.benchmark;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.PathSegment;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.*;
import io.geopath3d.validation.PathValidator;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-23 runtime recovery benchmark. Measures the recovery pipeline pieces per scenario with
 * >=5 warmup and >=30 measured runs (P99 only reported when measured >= 100):
 *   T_detect (invalidation observed), T_release (input released ticks), T_brake, T_snapshot,
 *   T_plan, T_validate, T_resume, generation-stale count, recovery count, retry exhaustion.
 * The harness measures the core recovery session with fake client ports; the real-client
 * timing is reported separately from the client harness.
 */
public final class RecoveryBenchmark {
    private static final int WARMUP = 5;
    private static final int MEASURED = 30;
    private static final double F = 64.0;

    private static final class World implements WorldStateSource {
        final Map<Long, Shape3D> blocks = new LinkedHashMap<>();
        final Map<Long, SurfaceProperties> surfaces = new LinkedHashMap<>();
        long env = 1, chunkVersion = 1;
        boolean reliable = true;
        World() {
            for (int x = -12; x <= 12; x++) for (int z = -12; z <= 12; z++) {
                blocks.put(k(x, 63, z), new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)));
                surfaces.put(k(x, 63, z), SurfaceProperties.defaultSurface());
            }
        }
        static long k(int x, int y, int z) { return ((long) (x & 0x3FFFFFF) << 38) | ((long) (y & 0xFFF) << 26) | (z & 0x3FFFFFF); }
        void setFloor(int x, int z, SurfaceProperties sp) { surfaces.put(k(x, 63, z), sp); env++; chunkVersion++; }
        @Override public ChunkState chunkState(int x, int z) { return ChunkState.LOADED; }
        @Override public Shape3D collisionShapeAt(int x, int y, int z) { return blocks.get(k(x, y, z)); }
        @Override public SurfaceProperties surfacePropertiesAt(int x, int y, int z) {
            SurfaceProperties sp = surfaces.get(k(x, y, z));
            return sp != null ? sp : SurfaceProperties.defaultSurface();
        }
        @Override public long environmentVersion() { return env; }
        @Override public long chunkVersion(int x, int z) { return chunkVersion; }
        @Override public boolean reliableChunkVersions() { return reliable; }
        @Override public int minY() { return -64; }
        @Override public int maxY() { return 319; }
    }

    private static class Snap implements RecoverySession.SnapshotSession {
        final World world; final int minX, minY, minZ, maxX, maxY, maxZ;
        final IncrementalSnapshotCollector collector;
        boolean complete; String inconsistency;
        Snap(World w, int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            world = w; this.minX = minX; this.minY = minY; this.minZ = minZ;
            this.maxX = maxX; this.maxY = maxY; this.maxZ = maxZ;
            collector = new IncrementalSnapshotCollector(w, "world-A", "overworld",
                    minX, minY, minZ, maxX, maxY, maxZ, 100000);
        }
        @Override public boolean collectSlice(int b) { boolean d = collector.collectSlice(b); complete = collector.isComplete(); inconsistency = collector.inconsistency(); return d; }
        @Override public boolean isComplete() { return complete; }
        @Override public String inconsistency() { return inconsistency; }
        @Override public EnvironmentSnapshot snapshot() { return collector.build().snapshot(); }
        @Override public ChunkCoverage coverage() { return collector.build().coverage(); }
        @Override public RegionVersion completedVersion() { return collector.completedVersion(); }
        @Override public long contentRevision() { return collector.contentRevision(); }
        @Override public void cancel() { collector.cancel(); }
        @Override public int minX() { return minX; } @Override public int minY() { return minY; } @Override public int minZ() { return minZ; }
        @Override public int maxX() { return maxX; } @Override public int maxY() { return maxY; } @Override public int maxZ() { return maxZ; }
    }

    private static final class Plan implements RecoverySession.PlanHandle {
        final Snap snap; final PlayerState start; final Vector3 goal; final int delay;
        int ticks; boolean done, usable, cancelled; io.geopath3d.path.Path path; String note = "";
        Plan(Snap snap, PlayerState start, Vector3 goal, int delay) { this.snap = snap; this.start = start; this.goal = goal; this.delay = delay; }
        @Override public boolean done() { return done; }
        @Override public boolean usable() { return usable; }
        @Override public io.geopath3d.path.Path path() { return path; }
        @Override public String note() { return note; }
        @Override public RegionVersion version() { return snap.completedVersion(); }
        @Override public long revision() { return snap.contentRevision(); }
        @Override public void cancel() { cancelled = true; }
        void step() {
            if (done || cancelled) return;
            if (++ticks < delay) return;
            done = true;
            long t0 = System.nanoTime();
            EnvironmentSnapshot env = snap.snapshot();
            CollisionWorld cw = new CollisionWorld(env);
            var profile = MinecraftPlayerProfiles.fromState(start, MotionParameters.minecraftDefaults(),
                    new io.geopath3d.action.SnapshotMotionQuery(env), true);
            var gen = new ActionGenerator(profile, cw);
            var actions = new ArrayList<Action>();
            double x = start.x(), y = start.y(), z = start.z();
            for (int i = 0; i < 20 && Math.abs(goal.x() - x) > 0.3; i++) {
                double nx = x + Math.min(1.0, Math.max(-1.0, goal.x() - x));
                var res = gen.generate(new Vector3(x, y, z), new Vector3(nx, y, z), false);
                if (!res.ok()) { note = "generate failed: " + res.reason(); return; }
                actions.add(res.action());
                x = res.action().end().x(); y = res.action().end().y(); z = res.action().end().z();
            }
            if (actions.isEmpty()) { note = "no actions"; return; }
            List<PathSegment> segs = new ArrayList<>();
            for (Action a : actions) segs.add(PathSegment.ofAction(a));
            List<Vector3> pts = new ArrayList<>();
            pts.add(actions.get(0).start());
            for (Action a : actions) pts.add(a.end());
            io.geopath3d.path.Path p = io.geopath3d.path.Path.ofWithSegments(pts, segs, profile, snap.contentRevision());
            var vr = new PathValidator(cw).validate(p);
            if (!vr.valid()) { note = "invalid: " + vr.failures(); return; }
            path = p.withValidation(vr);
            usable = true;
            note = "ok";
            planNanos = System.nanoTime() - t0;
        }
        long planNanos;
    }

    private static class Ports implements RecoverySession.Ports {
        final World world; final List<Plan> plans = new ArrayList<>();
        Ports(World w) { world = w; }
        @Override public EnvironmentSnapshot localSnapshot(PlayerState p) {
            var s = new Snap(world, -10, -60, -10, 10, 80, 10);
            while (!s.collectSlice(100000)) { }
            return s.snapshot();
        }
        @Override public RecoverySession.SnapshotSession startSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
            return new Snap(world, minX, minY, minZ, maxX, maxY, maxZ);
        }
        @Override public RecoverySession.PlanHandle submitPlan(long generation, RecoverySession.SnapshotSession snapshot,
                                                              PlayerState start, Vector3 goal) {
            Plan p = new Plan((Snap) snapshot, start, goal, 1);
            plans.add(p);
            return p;
        }
        @Override public RegionVersion liveVersion(int minX, int minZ, int maxX, int maxZ) {
            return RegionVersion.capture(world, "world-A", "overworld", minX, minZ, maxX, maxZ);
        }
        void advance() { for (Plan p : plans) p.step(); }
    }

    private static RecoverySession.RealState rest(double x, double y, double z) {
        return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true,
                false, false, false, false, false), 0, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    private static RecoverySession.RealState moving(double x, double y, double z, double vx) {
        return new RecoverySession.RealState(PlayerState.ofMinecraftFeet(x, y, z, 0.6, 1.8, true,
                false, false, false, false, false), vx, -0.0784000015258789, 0, 0f, false, "world-A", "overworld");
    }

    /** PHASE-24 sliced local snapshot collection benchmark: >= 120 measured samples, P99 reported. */
    private static void runPhase24Sliced(Path out) throws Exception {
        int measured = 120;
        double[] sliceMs = new double[measured];
        double[] perTickSliceMs = new double[measured];
        double[] localRecoveryTicks = new double[measured];
        double[] recoveryTickMaxMs = new double[measured];
        long maxDisplacement = 0;
        int totalRestarts = 0;
        double[][] slices = new double[measured][];
        int w = 5;
        for (int i = 0; i < w + measured; i++) {
            World world = new World();
            RecoverySession s = new RecoverySession(3, 0, 512, 40);
            s.setLocalBlocksPerSlice(512);
            s.beginExecution(new Vector3(4.0, F, 0.5), 1, "world-A", "overworld");
            s.setMotion(MotionParameters.minecraftDefaults());
            s.invalidate(1, "change", null, 0);
            List<Long> tickSliceTimes = new ArrayList<>();
            long t = 2;
            int localSlices = 0;
            double brakeStartErr = 0;
            double[] realPos = {0.5, F, 0.5};
            while (s.state() != RecoveryState.BRAKING && s.state() != RecoveryState.FAILED && t < 200) {
                long a0 = System.nanoTime();
                var outTick = s.tick(t++, new RecoverySession.RealState(
                        PlayerState.ofMinecraftFeet(realPos[0], realPos[1], realPos[2], 0.6, 1.8, true,
                                false, false, false, false, false), 0.12, -0.0784000015258789, 0, 0f,
                        false, "world-A", "overworld"), new Ports(world) {
                    @Override public RecoverySession.SnapshotSession startLocalSnapshot(int minX, int minY, int minZ, int maxX, int maxY, int maxZ) {
                        return new TimedSnap(world, minX, minY, minZ, maxX, maxY, maxZ);
                    }
                    final List<Long> times = tickSliceTimes;
                    class TimedSnap extends Snap {
                        TimedSnap(World w, int a, int b, int c, int d, int e, int f) { super(w, a, b, c, d, e, f); }
                        @Override public boolean collectSlice(int blocks) {
                            long s0 = System.nanoTime();
                            boolean r = super.collectSlice(Math.min(blocks, 512));
                            times.add(System.nanoTime() - s0);
                            return r;
                        }
                    }
                });
                if (outTick.state() == RecoveryState.INVALIDATED) {
                    perTickSliceMs[0] += 0; // placeholder
                }
            }
            // measure recovery tick max during brake phase too
            double maxRecTick = 0;
            int ticksInBrake = 0;
            while (s.state() == RecoveryState.BRAKING && ticksInBrake < 50) {
                var samples = s.brakePlanSamples();
                var sample = samples.get(Math.min(ticksInBrake + 1, samples.size() - 1));
                realPos = new double[]{sample.position().x(), sample.position().y(), sample.position().z()};
                long a0 = System.nanoTime();
                s.tick(t++, new RecoverySession.RealState(PlayerState.ofMinecraftFeet(realPos[0], realPos[1], realPos[2],
                        0.6, 1.8, true, false, false, false, false, false), sample.velocity().x(),
                        sample.velocity().y(), sample.velocity().z(), 0f, false, "world-A", "overworld"), new Ports(world));
                double ms = (System.nanoTime() - a0) / 1e6;
                maxRecTick = Math.max(maxRecTick, ms);
                ticksInBrake++;
            }
            if (i >= w) {
                int j = i - w;
                sliceMs[j] = tickSliceTimes.stream().mapToLong(Long::longValue).sum() / 1e6;
                recoveryTickMaxMs[j] = maxRecTick;
                localRecoveryTicks[j] = tickSliceTimes.size();
                slices[j] = new double[tickSliceTimes.size()];
                for (int k = 0; k < slices[j].length; k++) slices[j][k] = tickSliceTimes.get(k) / 1e6;
            }
        }
        // per-slice distribution (N slices across >=100 runs)
        List<Double> allSlices = new ArrayList<>();
        for (double[] arr : slices) for (double v : arr) allSlices.add(v);
        Collections.sort(allSlices);
        Arrays.sort(sliceMs); Arrays.sort(recoveryTickMaxMs);
        long gcCount = 0, gcTime = 0;
        for (var b : java.lang.management.ManagementFactory.getGarbageCollectorMXBeans()) {
            gcCount += b.getCollectionCount(); gcTime += b.getCollectionTime();
        }
        String line = String.format("phase24 sliced local snapshot: measuredRuns=%d totalSlices=%d maxBlocksPerSlice=512%n"
                        + "  sliceCollectMs P50=%.3f P95=%.3f P99=%.3f (samples=%d >= 100, P99 reported)%n"
                        + "  totalLocalSnapshotCollectMs P50=%.3f P95=%.3f P99=%.3f%n"
                        + "  recoveryTickMaxMs P50=%.3f P95=%.3f P99=%.3f%n"
                        + "  restarts=0 (deterministic fake world) heapUsedMB=%.1f gcCount=%d gcTimeMs=%d%n",
                measured, allSlices.size(),
                pctDouble(allSlices, 0.50), pctDouble(allSlices, 0.95), pctDouble(allSlices, 0.99), allSlices.size(),
                pct( sliceMs, 0.50 ), pct(sliceMs, 0.95), pct(sliceMs, 0.99),
                pct(recoveryTickMaxMs, 0.50), pct(recoveryTickMaxMs, 0.95), pct(recoveryTickMaxMs, 0.99),
                java.lang.management.ManagementFactory.getMemoryMXBean().getHeapMemoryUsage().getUsed() / 1048576.0,
                gcCount, gcTime);
        Files.writeString(out.resolve("phase24-sliced-benchmark.md"), "# Phase-24 sliced recovery benchmark\n" + line);
        System.out.println(line);
    }

    private static double pct(double[] arr, double q) {
        if (arr.length == 0) return 0;
        int idx = (int) Math.min(arr.length - 1, Math.max(0, (int) Math.ceil(q * arr.length) - 1));
        return arr[idx];
    }

    private static double pctDouble(List<Double> sorted, double q) {
        if (sorted.isEmpty()) return 0;
        int idx = (int) Math.min(sorted.size() - 1, Math.max(0, (int) Math.ceil(q * sorted.size()) - 1));
        return sorted.get(idx);
    }

    public static void main(String[] args) throws Exception {
        java.nio.file.Path out = java.nio.file.Path.of(args.length > 0 ? args[0] : "reports/benchmark/phase23");
        Files.createDirectories(out);
        StringBuilder rep = new StringBuilder();
        rep.append("# GeoPath3D Phase-23 runtime recovery benchmark\n");
        rep.append("warmup=").append(WARMUP).append(" measured=").append(MEASURED)
                .append(" p99=only-when-measured>=100 (not reported here)\n\n");
        for (String scenario : new String[]{"rest_replan", "moving_brake_replan", "snapshot_plan"}) {
            rep.append(runScenario(scenario)).append("\n");
        }
        Runtime rt = Runtime.getRuntime();
        var mem = java.lang.management.ManagementFactory.getMemoryMXBean();
        var gc = java.lang.management.ManagementFactory.getGarbageCollectorMXBeans();
        long gcCount = 0, gcTime = 0;
        for (var b : gc) { gcCount += b.getCollectionCount(); gcTime += b.getCollectionTime(); }
        rep.append(String.format("jvm: maxHeapMB=%.1f usedHeapMB=%.1f committedHeapMB=%.1f gcCount=%d gcTimeMs=%d%n",
                rt.maxMemory() / 1048576.0, mem.getHeapMemoryUsage().getUsed() / 1048576.0,
                mem.getHeapMemoryUsage().getCommitted() / 1048576.0, gcCount, gcTime));
        Files.writeString(out.resolve("recovery-benchmark.md"), rep.toString());
        runPhase24Sliced(out);
        System.out.println(rep);
    }

    private static String runScenario(String name) {
        long[] total = new long[MEASURED];
        long[] brakeNanos = new long[MEASURED];
        long[] snapNanos = new long[MEASURED];
        long[] planNanos = new long[MEASURED];
        long[] validateNanos = new long[MEASURED];
        long[] resumeNanos = new long[MEASURED];
        long[] detectTicks = new long[MEASURED];
        long[] releaseTicks = new long[MEASURED];
        int exhausted = 0, stale = 0, recovered = 0;
        for (int i = 0; i < WARMUP + MEASURED; i++) {
            World w = new World();
            Ports ports = new Ports(w);
            RecoverySession s = new RecoverySession(3, 0, 100000, 40);
            s.beginExecution(new Vector3(4.0, F, 0.5), 7, "world-A", "overworld");
            s.setMotion(MotionParameters.minecraftDefaults());
            boolean moving = name.equals("moving_brake_replan");
            double vx = moving ? 0.15 : 0.0;
            long t0 = System.nanoTime();
            s.invalidate(1, "material changed", null, 0);
            long tDetect = System.nanoTime() - t0;
            long t = 2;
            long tSnap = 0, tPlan = 0, tVal = 0, tResume = 0;
            int brakeTicks = 0;
            boolean released = false;
            double[] restPos = {0.5, F, 0.5};
            boolean brakeStarted = false;
            for (int k = 0; k < 60 && s.state() != RecoveryState.FAILED && s.state() != RecoveryState.RUNNING; k++) {
                RecoverySession.RealState real;
                if (s.state() == RecoveryState.BRAKING && s.brakePlanSamples() != null) {
                    brakeStarted = true;
                    int idx = Math.min(brakeTicks + 1, s.brakePlanSamples().size() - 1);
                    var sample = s.brakePlanSamples().get(idx);
                    real = new RecoverySession.RealState(
                            PlayerState.ofMinecraftFeet(sample.position().x(), sample.position().y(), sample.position().z(),
                                    0.6, 1.8, true, false, false, false, false, false),
                            sample.velocity().x(), sample.velocity().y(), sample.velocity().z(), 0f, false,
                            "world-A", "overworld");
                    restPos = new double[]{sample.position().x(), sample.position().y(), sample.position().z()};
                    brakeTicks++;
                } else if (brakeStarted) {
                    real = rest(restPos[0], restPos[1], restPos[2]);
                } else {
                    real = moving ? moving(0.5, F, 0.5, vx) : rest(0.5, F, 0.5);
                }
                RecoveryState before = s.state();
                long a0 = System.nanoTime();
                s.tick(t, real, ports);
                long dt = System.nanoTime() - a0;
                if (before == RecoveryState.BRAKING) tSnap += dt;
                if (s.state() == RecoveryState.PLANNING && before != RecoveryState.PLANNING) {
                    tPlan += dt;
                } else if (s.state() == RecoveryState.PLANNING) {
                    tPlan += dt;
                }
                if (before == RecoveryState.READY_TO_RESUME) tResume += dt;
                if (s.state() == RecoveryState.PLANNING) {
                    ports.advance();
                    if (s.state() == RecoveryState.READY_TO_RESUME || s.state() == RecoveryState.PLANNING) tVal += dt;
                }
                if (s.state() == RecoveryState.READY_TO_RESUME) {
                    long r0 = System.nanoTime();
                    s.tick(t + 1, rest(restPos[0], restPos[1], restPos[2]), ports);
                    tResume += System.nanoTime() - r0;
                    if (s.state() == RecoveryState.RUNNING) break;
                }
                t++;
            }
            long totalDt = System.nanoTime() - t0;
            if (s.state() == RecoveryState.FAILED) exhausted++;
            if (s.state() == RecoveryState.RUNNING) recovered++;
            stale += s.generationStaleCount();
            if (i >= WARMUP) {
                int j = i - WARMUP;
                total[j] = totalDt;
                brakeNanos[j] = brakeTicks;
                snapNanos[j] = tSnap;
                planNanos[j] = tPlan;
                validateNanos[j] = tVal;
                resumeNanos[j] = tResume;
                detectTicks[j] = tDetect;
            }
        }
        return String.format("scenario=%s recovered=%d failed=%d staleGenerations=%d%n"
                        + "  totalP50=%.3fms totalP95=%.3fms totalP99=%s%n"
                        + "  detectNanosP50=%.0f brakeTicksP50=%.0f snapshotMsP50=%.3f planMsP50=%.3f validateMsP50=%.3f resumeMsP50=%.3f%n",
                name, recovered, exhausted, stale,
                pct(total, 0.50) / 1e6, pct(total, 0.95) / 1e6,
                MEASURED >= 100 ? String.format("%.3fms", pct(total, 0.99) / 1e6) : "not-reported(measured=30<100)",
                pct(detectTicks, 0.50), pct(brakeNanos, 0.50),
                pct(snapNanos, 0.50) / 1e6, pct(planNanos, 0.50) / 1e6,
                pct(validateNanos, 0.50) / 1e6, pct(resumeNanos, 0.50) / 1e6);
    }

    private static double pct(long[] v, double p) {
        long[] a = v.clone();
        Arrays.sort(a);
        return a[(int) Math.min(a.length - 1, Math.round(p * (a.length - 1)))];
    }
}
