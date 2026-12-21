package io.geopath3d.debug;

import io.geopath3d.math.Vector3;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * One JSON Lines event. No large JSON dependency: writes a minimal object manually.
 * Debug never changes algorithm results and allocates nothing when disabled.
 */
public final class DebugEvent {
    private final Map<String, Object> fields = new LinkedHashMap<>();

    public DebugEvent(String eventType, String queryId) {
        fields.put("schemaVersion", 1);
        fields.put("queryId", queryId);
        fields.put("eventType", eventType);
    }

    public DebugEvent elapsedNanos(long v) { fields.put("elapsedNanos", v); return this; }
    public DebugEvent environmentRevision(long v) { fields.put("environmentRevision", v); return this; }
    public DebugEvent nodeId(String v) { fields.put("nodeId", v); return this; }
    public DebugEvent position(Vector3 v) { fields.put("position", v == null ? null : new double[]{v.x(), v.y(), v.z()}); return this; }
    public DebugEvent parentId(String v) { fields.put("parentId", v); return this; }
    public DebugEvent cost(double v) { fields.put("cost", v); return this; }
    public DebugEvent reason(String v) { fields.put("reason", v); return this; }

    public Map<String, Object> fields() { return java.util.Collections.unmodifiableMap(fields); }

    /** Minimal JSON serialization with no escaping surprises (values are numbers/strings/arrays/null). */
    public String toJsonLine() {
        StringBuilder sb = new StringBuilder(128);
        sb.append('{');
        boolean first = true;
        for (Map.Entry<String, Object> e : fields.entrySet()) {
            if (!first) sb.append(',');
            first = false;
            sb.append('"').append(e.getKey()).append("\":");
            Object v = e.getValue();
            if (v == null) sb.append("null");
            else if (v instanceof Number || v instanceof Boolean) sb.append(v);
            else if (v instanceof double[] a) {
                sb.append('[').append(a[0]).append(',').append(a[1]).append(',').append(a[2]).append(']');
            } else sb.append('"').append(escape(String.valueOf(v))).append('"');
        }
        sb.append('}');
        return sb.toString();
    }

    private static String escape(String s) {
        StringBuilder out = new StringBuilder(s.length());
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"' -> out.append("\\\"");
                case '\\' -> out.append("\\\\");
                case '\n' -> out.append("\\n");
                case '\r' -> out.append("\\r");
                case '\t' -> out.append("\\t");
                default -> {
                    if (c < 0x20) out.append(String.format("\\u%04x", (int) c));
                    else out.append(c);
                }
            }
        }
        return out.toString();
    }
}
