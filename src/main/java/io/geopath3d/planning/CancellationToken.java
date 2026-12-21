package io.geopath3d.planning;

import java.util.concurrent.atomic.AtomicBoolean;

/** Thread-safe cooperative cancellation flag. Checked inside search loops and expensive operations. */
public final class CancellationToken {
    private final AtomicBoolean cancelled = new AtomicBoolean(false);
    public void cancel() { cancelled.set(true); }
    public boolean isCancelled() { return cancelled.get(); }
    public static CancellationToken none() { return new CancellationToken(); }
}
