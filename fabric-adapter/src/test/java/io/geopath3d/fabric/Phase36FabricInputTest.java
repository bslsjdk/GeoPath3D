package io.geopath3d.fabric;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Field;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-36: input takeover/release and auto-jump recovery reliability regressions.
 */
class Phase36FabricInputTest {
    private static final class FakeStore implements PlayerInputAdapter.AutoJumpStore {
        boolean value = true;
        boolean failSet;
        int sets;
        @Override public Boolean get() { return value; }
        @Override public void set(boolean v) {
            if (failSet) throw new IllegalStateException("options locked");
            value = v; sets++;
        }
    }

    @AfterEach void resetStore() {
        PlayerInputAdapter.setAutoJumpStore(new FakeStore());
    }

    private static void tickInjected(PlayerInputAdapter a) throws Exception {
        Field f = PlayerInputAdapter.class.getDeclaredField("injected");
        f.setAccessible(true);
        Object injected = f.get(a);
        injected.getClass().getMethod("tick", boolean.class, float.class).invoke(injected, false, 1f);
    }

    private static void setActive(PlayerInputAdapter a, boolean active) throws Exception {
        Field f = PlayerInputAdapter.class.getDeclaredField("active");
        f.setAccessible(true);
        f.setBoolean(a, active);
    }

    @Test void pendingAutoJumpRestoreIsRetriedAndNeverOverwrittenByForcedOffValue() {
        FakeStore store = new FakeStore();
        PlayerInputAdapter.setAutoJumpStore(store);
        PlayerInputAdapter a = new PlayerInputAdapter();
        a.captureAutoJump();
        assertFalse(store.value, "control forces auto-jump off");
        assertEquals(Boolean.TRUE, a.savedAutoJump());
        store.failSet = true;
        a.release();
        assertEquals(Boolean.TRUE, a.savedAutoJump(), "failed restore keeps the original true value");
        assertEquals(1, a.autoJumpRestoreFailures());
        assertEquals(1, store.sets);
        // A new begin while the store still holds the forced-off value: the pending original
        // `true` must be restored and captured again, never overwritten with `false`.
        store.failSet = false;
        a.captureAutoJump();
        assertFalse(store.value, "auto-jump must be off while control is active");
        assertEquals(Boolean.TRUE, a.savedAutoJump(), "the original true value must survive a re-begin");
        assertNull(a.autoJumpRestoreDiagnostic(), "successful retry clears the failure diagnostic");
        a.release();
        assertTrue(store.value, "the original true value must be restored on final release");
        assertNull(a.savedAutoJump());
    }

    @Test void releaseClearsManualTakeoverAndUsedValues() throws Exception {
        PlayerInputAdapter a = new PlayerInputAdapter();
        setActive(a, true);
        a.apply(1, 0, true);
        tickInjected(a);
        assertArrayEquals(new double[]{1, 0, 1}, a.lastUsed());
        Field m = PlayerInputAdapter.class.getDeclaredField("manualTakeover");
        m.setAccessible(true);
        m.setBoolean(a, true);
        a.release();
        assertFalse(a.isActive());
        assertFalse(a.manualTakeover(), "release must clear the manual takeover latch");
        assertArrayEquals(new double[]{0, 0, 0}, a.lastUsed(), "release must not keep reporting stale used input");
    }

    @Test void nonFiniteApplyProducesZeroIntent() throws Exception {
        PlayerInputAdapter a = new PlayerInputAdapter();
        setActive(a, true);
        a.apply(Double.NaN, Double.POSITIVE_INFINITY, true);
        tickInjected(a);
        assertArrayEquals(new double[]{0, 0, 1}, a.lastUsed());
        a.release();
    }
}
