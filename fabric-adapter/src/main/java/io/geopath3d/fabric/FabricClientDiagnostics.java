package io.geopath3d.fabric;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-22: bounded diagnostics for adapter lifecycle events (auto-jump restore failures,
 * rejected required-mode planning requests). Client thread only.
 */
public final class FabricClientDiagnostics {
    private static final int MAX = 64;
    private static final List<String> EVENTS = new ArrayList<>();

    private FabricClientDiagnostics() {}

    public static synchronized void record(String tag, PlayerInputAdapter adapter) {
        if (EVENTS.size() >= MAX) EVENTS.remove(0);
        String diag = adapter == null ? null : adapter.autoJumpRestoreDiagnostic();
        EVENTS.add(tag + ": " + (diag == null ? "ok" : diag)
                + " (failures=" + (adapter == null ? 0 : adapter.autoJumpRestoreFailures()) + ")");
    }

    public static synchronized void record(String tag, String message) {
        if (EVENTS.size() >= MAX) EVENTS.remove(0);
        EVENTS.add(tag + ": " + message);
    }

    public static synchronized List<String> events() { return List.copyOf(EVENTS); }
    public static synchronized void clear() { EVENTS.clear(); }
}
