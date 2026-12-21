package io.geopath3d.debug;

/** Sink for JSON Lines debug events. Null sink is a no-op that allocates nothing. */
@FunctionalInterface
public interface DebugSink {
    void emit(DebugEvent event);

    static DebugSink none() { return event -> {}; }
}
