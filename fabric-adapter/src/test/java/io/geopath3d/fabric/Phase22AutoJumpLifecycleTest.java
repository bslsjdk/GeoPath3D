package io.geopath3d.fabric;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22 P1: the player's original auto-jump setting is restored on every exit path
 * (normal release, failure, stale, stop, manual takeover, world switch, disconnect, client
 * termination) and a restore failure is recorded, never silently lost.
 */
class Phase22AutoJumpLifecycleTest {
    private static final class FakeStore implements PlayerInputAdapter.AutoJumpStore {
        boolean value = true;
        boolean failSet;
        boolean failGet;
        int sets;
        @Override public Boolean get() { if (failGet) throw new IllegalStateException("no client"); return value; }
        @Override public void set(boolean v) {
            if (failSet) throw new IllegalStateException("options locked");
            value = v; sets++;
        }
    }

    @AfterEach void resetStore() {
        PlayerInputAdapter.setAutoJumpStore(new FakeStore());
    }

    private static PlayerInputAdapter begun(FakeStore store) {
        PlayerInputAdapter.setAutoJumpStore(store);
        PlayerInputAdapter a = new PlayerInputAdapter();
        a.captureAutoJump();
        return a;
    }

    @Test void captureDisablesAndReleaseRestoresTrueValue() {
        FakeStore store = new FakeStore();
        PlayerInputAdapter a = begun(store);
        assertFalse(store.value, "auto-jump must be off during control");
        assertEquals(Boolean.TRUE, a.savedAutoJump());
        a.release();
        assertTrue(store.value, "the original true value must be restored");
        assertNull(a.autoJumpRestoreDiagnostic());
        assertEquals(0, a.autoJumpRestoreFailures());
    }

    @Test void originalFalseIsRestoredAndNeverForcedOn() {
        FakeStore store = new FakeStore();
        store.value = false;
        PlayerInputAdapter a = begun(store);
        assertFalse(store.value);
        a.release();
        assertFalse(store.value);
        assertNull(a.autoJumpRestoreDiagnostic());
    }

    @Test void releaseIsIdempotentAndRestoresOnlyOnce() {
        FakeStore store = new FakeStore();
        PlayerInputAdapter a = begun(store);
        a.release();
        int setsAfterFirst = store.sets;
        a.release();
        assertEquals(setsAfterFirst, store.sets, "second release must not write again");
        assertTrue(store.value);
    }

    @Test void restoreFailureKeepsSavedValueAndRecordsDiagnostic() {
        FakeStore store = new FakeStore();
        PlayerInputAdapter a = begun(store);
        store.failSet = true;
        a.release();
        assertEquals(Boolean.TRUE, a.savedAutoJump(), "the saved value must not be lost on failure");
        assertEquals(1, a.autoJumpRestoreFailures());
        assertNotNull(a.autoJumpRestoreDiagnostic());
        assertTrue(a.autoJumpRestoreDiagnostic().contains("autoJump restore failed"), a.autoJumpRestoreDiagnostic());
        // a later release (adapter still has an execution opportunity) retries and succeeds
        store.failSet = false;
        a.release();
        assertTrue(store.value, "a later release must restore the value");
        assertNull(a.savedAutoJump());
        assertEquals(1, a.autoJumpRestoreFailures(), "the earlier failure stays recorded");
    }

    @Test void missingClientAtCaptureIsRecordedNotDefaulted() {
        FakeStore store = new FakeStore();
        store.failGet = true;
        PlayerInputAdapter a = begun(store);
        assertNull(a.savedAutoJump(), "no value was captured, so nothing may be forced on restore");
        assertNotNull(a.autoJumpRestoreDiagnostic());
        assertTrue(a.autoJumpRestoreDiagnostic().contains("could not be captured"), a.autoJumpRestoreDiagnostic());
        a.release();
        assertTrue(store.value, "without a captured value the store must be left untouched");
    }

    @Test void mismatchAfterRestoreIsDiagnosed() {
        FakeStore store = new FakeStore();
        PlayerInputAdapter a = begun(store);
        store.failSet = false;
        // simulate a store that silently ignores writes: set() succeeds but get() still returns false
        PlayerInputAdapter.setAutoJumpStore(new PlayerInputAdapter.AutoJumpStore() {
            boolean v = false;
            @Override public Boolean get() { return v; }
            @Override public void set(boolean value) { /* silently ignored */ }
        });
        a.release();
        assertEquals(1, a.autoJumpRestoreFailures());
        assertNotNull(a.autoJumpRestoreDiagnostic());
        assertTrue(a.autoJumpRestoreDiagnostic().contains("mismatch"), a.autoJumpRestoreDiagnostic());
        assertEquals(Boolean.TRUE, a.savedAutoJump());
    }

    @Test void diagnosticsRecordLifecycleTags() {
        FabricClientDiagnostics.clear();
        FakeStore store = new FakeStore();
        PlayerInputAdapter a = begun(store);
        a.release();
        FabricClientDiagnostics.record("client-stopping", a);
        var events = FabricClientDiagnostics.events();
        assertEquals(1, events.size());
        assertTrue(events.get(0).startsWith("client-stopping: ok"), events.get(0));
    }
}
