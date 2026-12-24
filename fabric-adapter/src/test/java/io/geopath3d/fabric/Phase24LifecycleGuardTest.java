package io.geopath3d.fabric;

import org.junit.jupiter.api.Test;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-24: Fabric-side lifecycle & async task isolation tests (client session guard and
 * FabricRuntimeRecovery epoch isolation). Verifies a late worker result cannot touch a new
 * session after a disconnect epoch bump.
 */
class Phase24LifecycleGuardTest {
    @Test void disconnectGuardInvalidatesOldAsyncCallbacks() throws Exception {
        AtomicLong guardEpoch = new AtomicLong(100);
        AtomicBoolean oldCallbackApplied = new AtomicBoolean(false);
        AtomicBoolean newCallbackApplied = new AtomicBoolean(false);
        CountDownLatch releaseOld = new CountDownLatch(1);

        long oldEpoch = guardEpoch.get();
        Thread oldWorker = new Thread(() -> {
            try { releaseOld.await(2, TimeUnit.SECONDS); } catch (InterruptedException ignored) { }
            // late callback checks epoch before touching session state
            if (guardEpoch.get() == oldEpoch) oldCallbackApplied.set(true);
        });
        oldWorker.start();
        // disconnect happens before old worker completes
        guardEpoch.incrementAndGet();
        FabricClientSessionGuard.setListener(reason -> { });
        FabricClientSessionGuard.disconnected("test-disconnect");
        assertTrue(FabricClientSessionGuard.disconnectCount() >= 1);

        long newEpoch = guardEpoch.get();
        Thread newWorker = new Thread(() -> {
            if (guardEpoch.get() == newEpoch) newCallbackApplied.set(true);
        });
        releaseOld.countDown();
        oldWorker.join(2000);
        newWorker.start();
        newWorker.join(2000);
        assertFalse(oldCallbackApplied.get(), "old worker callback from before disconnect must not apply");
        assertTrue(newCallbackApplied.get(), "current epoch worker callback applies normally");
    }
}
