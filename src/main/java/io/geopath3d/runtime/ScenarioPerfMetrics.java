package io.geopath3d.runtime;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-29: per-scenario timing and resource metrics for real-client acceptance runs.
 *
 * Pure data accumulator (no Minecraft dependency so it is unit-testable on the JVM):
 * records phase tick counts for each scenario, heap peak and GC time deltas, and computes
 * P50 / P95 / P99 over completed scenarios. Emitted as an EXTRA "metrics" section in the
 * acceptance JSON — never changes any existing pass/fail field or threshold.
 */
public final class ScenarioPerfMetrics {
    private final Map<String, List<Long>> phaseTotals = new LinkedHashMap<>();
    private final List<Long> scenarioTicks = new ArrayList<>();
    private long gcTimeBaseline = -1;

    /** Immutable per-scenario record (all times in client ticks, 20 ticks = 1s wall at full speed). */
    public record Entry(String scenario, long cleanTicks, long setupTicks, long collectTicks,
                        long planWaitTicks, long execTicks, long totalTicks, long heapPeakBytes,
                        long gcMs, boolean isolationOk, String isolationDetail) {
        public String toJson() {
            return "{\"scenario\":\"" + esc(scenario) + "\",\"cleanTicks\":" + cleanTicks
                    + ",\"setupTicks\":" + setupTicks + ",\"collectTicks\":" + collectTicks
                    + ",\"planWaitTicks\":" + planWaitTicks + ",\"execTicks\":" + execTicks
                    + ",\"totalTicks\":" + totalTicks + ",\"heapPeakMB\":" + (heapPeakBytes / (1024 * 1024))
                    + ",\"gcMs\":" + gcMs + ",\"isolationOk\":" + isolationOk + ",\"isolationDetail\":\""
                    + esc(isolationDetail) + "\"}";
        }
    }

    private final List<Entry> entries = new ArrayList<>();

    public static long currentGcTimeMs() {
        long total = 0;
        for (GarbageCollectorMXBean b : ManagementFactory.getGarbageCollectorMXBeans()) {
            long v = b.getCollectionTime();
            if (v > 0) total += v;
        }
        return total;
    }

    public void add(Entry e) { entries.add(e); }
    public void clear() { entries.clear(); }
    public List<Entry> entries() { return List.copyOf(entries); }

    /** Linear-interpolated percentile in [0,1] over the sorted copy of values. */
    public static double percentile(List<Long> values, double q) {
        if (values.isEmpty()) return 0;
        List<Long> s = new ArrayList<>(values);
        Collections.sort(s);
        double pos = Math.min(1.0, Math.max(0.0, q)) * (s.size() - 1);
        int lo = (int) Math.floor(pos), hi = (int) Math.ceil(pos);
        double f = pos - lo;
        return s.get(lo) + (s.get(hi) - s.get(lo)) * f;
    }

    private static String percentilesJson(String name, List<Long> values) {
        return "\"" + name + "\":{\"P50\":" + (long) percentile(values, 0.50)
                + ",\"P95\":" + (long) percentile(values, 0.95)
                + ",\"P99\":" + (long) percentile(values, 0.99) + "}";
    }

    public String toJsonObject() {
        List<Long> clean = new ArrayList<>(), coll = new ArrayList<>(), plan = new ArrayList<>(), exec = new ArrayList<>(), tot = new ArrayList<>();
        for (Entry e : entries) {
            clean.add(e.cleanTicks()); coll.add(e.collectTicks()); plan.add(e.planWaitTicks());
            exec.add(e.execTicks()); tot.add(e.totalTicks());
        }
        StringBuilder sb = new StringBuilder("{\"scenarioCount\":").append(entries.size()).append(',');
        sb.append(percentilesJson("totalTicks", tot)).append(',')
          .append(percentilesJson("cleanTicks", clean)).append(',')
          .append(percentilesJson("collectTicks", coll)).append(',')
          .append(percentilesJson("planWaitTicks", plan)).append(',')
          .append(percentilesJson("execTicks", exec)).append(",\"scenarios\":[");
        for (int i = 0; i < entries.size(); i++) {
            sb.append(entries.get(i).toJson());
            if (i + 1 < entries.size()) sb.append(',');
        }
        sb.append("]}");
        return sb.toString();
    }

    private static String esc(String s) { return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\""); }
}
