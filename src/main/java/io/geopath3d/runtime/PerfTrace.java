package io.geopath3d.runtime;

import java.lang.management.ManagementFactory;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;

/**
 * PHASE-37: optional, allocation-free-at-sample-time stage profiler.
 *
 * Disabled by default: every entry point is a single volatile read and returns immediately.
 * When enabled (real-client perf harness / phone benchmark), fixed-size primitive ring buffers
 * record wall nanos, thread CPU nanos and thread allocated bytes per stage; no per-sample
 * objects are created. Raw samples are preserved via {@link #rawJson()}.
 */
public final class PerfTrace {
    private static final int CAP = 16384;
    private static volatile boolean enabled;
    private static final Map<String, Stage> STAGES = new ConcurrentHashMap<>();
    private static final com.sun.management.ThreadMXBean TMX = tmx();
    private static final long MAIN_THREAD_ID = Thread.currentThread().getId();

    private PerfTrace() {}

    private static com.sun.management.ThreadMXBean tmx() {
        try {
            var b = ManagementFactory.getThreadMXBean();
            if (b instanceof com.sun.management.ThreadMXBean t) {
                if (t.isThreadAllocatedMemorySupported() && !t.isThreadAllocatedMemoryEnabled())
                    t.setThreadAllocatedMemoryEnabled(true);
                return t;
            }
        } catch (RuntimeException ignored) { }
        return null;
    }

    public static void setEnabled(boolean v) { enabled = v; }
    public static boolean enabled() { return enabled; }
    public static long mainThreadId() { return MAIN_THREAD_ID; }

    private static final class Stage {
        final long[] nanos = new long[CAP];
        final long[] cpu = new long[CAP];
        final long[] alloc = new long[CAP];
        final long[] thread = new long[CAP];
        final AtomicInteger cursor = new AtomicInteger();
        final AtomicLong total = new AtomicLong();

        void add(long n, long c, long a, long tid) {
            long idx = total.getAndIncrement();
            int slot = (int) (idx % CAP);
            nanos[slot] = n; cpu[slot] = c; alloc[slot] = a; thread[slot] = tid;
            cursor.set((int) Math.min(CAP, total.get()));
        }
        int count() { return (int) Math.min(CAP, total.get()); }
    }

    private static Stage stage(String name) {
        return STAGES.computeIfAbsent(name, k -> new Stage());
    }

    /** Returns a start token (0 when disabled). */
    public static long begin() { return enabled ? System.nanoTime() : 0L; }
    /** Returns a start token even for CPU/allocation-only recording. */
    public static long beginCpu() { return enabled ? (1L | System.nanoTime()) : 0L; }

    public static long allocNow() {
        if (!enabled || TMX == null) return 0L;
        try { return TMX.getCurrentThreadAllocatedBytes(); } catch (RuntimeException e) { return 0L; }
    }
    public static long cpuNow() {
        if (!enabled || TMX == null) return 0L;
        try { return TMX.getCurrentThreadCpuTime(); } catch (RuntimeException e) { return 0L; }
    }

    /** Records a completed stage sample from a token returned by {@link #begin()}. */
    public static void record(String name, long token, long allocStart, long cpuStart) {
        if (token == 0L) return;
        long n = System.nanoTime() - token;
        long a = allocStart == 0L ? 0L : allocNow() - allocStart;
        long c = cpuStart == 0L ? 0L : cpuNow() - cpuStart;
        stage(name).add(n, c, a, Thread.currentThread().getId());
    }

    /** Records a sample with explicit nanos/cpu/alloc (already measured). */
    public static void recordNanos(String name, long nanos, long cpuNanos, long allocBytes) {
        if (!enabled) return;
        stage(name).add(nanos, cpuNanos, allocBytes, Thread.currentThread().getId());
    }

    public static long[] rawNanos(String name) {
        Stage s = STAGES.get(name);
        if (s == null) return new long[0];
        return java.util.Arrays.copyOf(s.nanos, s.count());
    }
    public static long[] rawCpu(String name) {
        Stage s = STAGES.get(name);
        if (s == null) return new long[0];
        return java.util.Arrays.copyOf(s.cpu, s.count());
    }
    public static long[] rawAlloc(String name) {
        Stage s = STAGES.get(name);
        if (s == null) return new long[0];
        return java.util.Arrays.copyOf(s.alloc, s.count());
    }
    public static long totalSamples(String name) {
        Stage s = STAGES.get(name);
        return s == null ? 0 : s.total.get();
    }

    public static void reset() { STAGES.clear(); }

    private static long pct(long[] sorted, int pct) {
        if (sorted.length == 0) return 0;
        int idx = Math.min(sorted.length - 1, (int) Math.ceil(pct / 100.0 * sorted.length) - 1);
        return sorted[Math.max(0, idx)];
    }

    public static String summaryJson() {
        StringBuilder sb = new StringBuilder("{\n");
        boolean first = true;
        for (String name : new java.util.TreeSet<>(STAGES.keySet())) {
            Stage s = STAGES.get(name);
            int n = s.count();
            if (n == 0) continue;
            long[] na = java.util.Arrays.copyOf(s.nanos, n);
            long[] ca = java.util.Arrays.copyOf(s.cpu, n);
            long[] aa = java.util.Arrays.copyOf(s.alloc, n);
            long[] ta = java.util.Arrays.copyOf(s.thread, n);
            long maxN = 0; long sumN = 0; long sumA = 0; long maxA = 0; long sumC = 0;
            int mainCount = 0; int workerCount = 0;
            for (int i = 0; i < n; i++) {
                maxN = Math.max(maxN, na[i]); sumN += na[i];
                sumA += aa[i]; maxA = Math.max(maxA, aa[i]); sumC += ca[i];
                if (ta[i] == MAIN_THREAD_ID) mainCount++; else workerCount++;
            }
            java.util.Arrays.sort(na);
            java.util.Arrays.sort(ca);
            if (!first) sb.append(",\n");
            first = false;
            sb.append("  \"").append(name).append("\": {")
              .append("\"samples\":").append(s.total.get())
              .append(",\"ring\":").append(n)
              .append(",\"p50us\":").append(pct(na, 50) / 1000.0)
              .append(",\"p95us\":").append(pct(na, 95) / 1000.0)
              .append(",\"p99us\":").append(pct(na, 99) / 1000.0)
              .append(",\"maxus\":").append(maxN / 1000.0)
              .append(",\"meanus\":").append(n == 0 ? 0 : (sumN / (double) n) / 1000.0)
              .append(",\"cpuP50us\":").append(pct(ca, 50) / 1000.0)
              .append(",\"cpuP95us\":").append(pct(ca, 95) / 1000.0)
              .append(",\"allocMeanBytes\":").append(n == 0 ? 0 : sumA / n)
              .append(",\"allocMaxBytes\":").append(maxA)
              .append(",\"mainSamples\":").append(mainCount)
              .append(",\"workerSamples\":").append(workerCount)
              .append("}");
        }
        sb.append("\n}");
        return sb.toString();
    }

    public static String rawJson() {
        StringBuilder sb = new StringBuilder("{\n");
        boolean first = true;
        for (String name : new java.util.TreeSet<>(STAGES.keySet())) {
            Stage s = STAGES.get(name);
            int n = s.count();
            if (n == 0) continue;
            if (!first) sb.append(",\n");
            first = false;
            sb.append("  \"").append(name).append("\": {\"nanos\":[");
            for (int i = 0; i < n; i++) { if (i > 0) sb.append(','); sb.append(s.nanos[i]); }
            sb.append("],\"cpu\":[");
            for (int i = 0; i < n; i++) { if (i > 0) sb.append(','); sb.append(s.cpu[i]); }
            sb.append("],\"alloc\":[");
            for (int i = 0; i < n; i++) { if (i > 0) sb.append(','); sb.append(s.alloc[i]); }
            sb.append("],\"thread\":[");
            for (int i = 0; i < n; i++) { if (i > 0) sb.append(','); sb.append(s.thread[i]); }
            sb.append("]}");
        }
        sb.append("\n}");
        return sb.toString();
    }
}
