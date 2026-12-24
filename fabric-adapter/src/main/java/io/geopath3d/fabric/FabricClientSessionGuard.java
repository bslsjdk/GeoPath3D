package io.geopath3d.fabric;

/**
 * PHASE-24: client-session guard used by the real disconnect mixin and by client lifecycle.
 * Keeping the hook bridge tiny avoids pulling Fabric execution classes into ClientConnection.
 */
public final class FabricClientSessionGuard {
    public interface Listener { void onDisconnected(String reason); }
    private static volatile Listener listener;
    private static volatile long disconnectCount;

    private FabricClientSessionGuard() {}
    public static void setListener(Listener l) { listener = l; }
    public static long disconnectCount() { return disconnectCount; }
    public static void disconnected(String reason) {
        disconnectCount++;
        Listener l = listener;
        if (l != null) l.onDisconnected(reason);
    }
}
