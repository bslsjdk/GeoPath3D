package io.geopath3d.fabric;

import io.geopath3d.planning.SearchBudget;
import io.geopath3d.runtime.NavigationCoordinator;
import org.junit.jupiter.api.Test;

import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22 P1: request modes must fail safely. PHYSICS_ACTIONS_REQUIRED never silently falls
 * back to straight-line planning; when the live motion parameters cannot be read the request is
 * rejected with a reason naming the missing source, and GEOMETRIC_ONLY stays available for
 * callers that explicitly want the old path mode.
 */
class Phase22SafeFailTest {
    @Test void requiredModeRejectsWithoutMotionSource() throws Exception {
        FabricNavigationService service = new FabricNavigationService();
        try {
            var future = service.submitRequired(null, null, null, 0.5, SearchBudget.unlimited());
            var res = future.get(5, TimeUnit.SECONDS);
            assertEquals(NavigationCoordinator.Status.REJECTED, res.status(),
                    "missing physics parameters must be rejected, got " + res.status());
            assertNotNull(res.note());
            assertTrue(res.note().contains("required physics parameter"),
                    "rejection must name the missing parameter source: " + res.note());
            assertNull(res.path(), "a rejected required-mode request must not return a path");
        } finally {
            service.shutdown();
        }
    }

    @Test void geometricOnlyModeDoesNotReadMotion() throws Exception {
        FabricNavigationService service = new FabricNavigationService();
        try {
            // null snapshot fails the argument check of the inner submit; but mode dispatch must
            // not attempt to read motion for GEOMETRIC_ONLY (no NPE from the motion reader).
            assertThrows(IllegalArgumentException.class,
                    () -> service.submit(null, null, null, 0.5, SearchBudget.unlimited(),
                            FabricNavigationService.Mode.GEOMETRIC_ONLY));
        } finally {
            service.shutdown();
        }
    }

    @Test void rejectedResultCarriesNoUsablePath() {
        // the static rejected result constructor used by the motion reader
        var r = new FabricNavigationService.Result(0, NavigationCoordinator.Status.REJECTED,
                null, "required physics parameter source unavailable", 0, 0, 0, false, false, null);
        assertFalse(r.usable());
        assertNull(r.path());
    }
}
