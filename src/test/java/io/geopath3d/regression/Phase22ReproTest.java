package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionTrajectoryVerifier;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-22 P0 repro against the Phase-21 code: declared rest vs real terminal velocity. */
class Phase22ReproTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    private static CollisionWorld world(Phase21Fixture.Env env) { return env.world(); }

    @Test void walkDeclaredTerminalVelocityMatchesRealSample() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        ActionGenerator.Result r = new ActionGenerator(PROFILE, w)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false);
        assertTrue(r.ok(), r.reason());
        Action a = r.action();
        assertEquals(a.trajectory().end().velocity(), a.terminalVelocity(),
                "declared terminal velocity must equal the last sample velocity");
        assertEquals(a.trajectory().start().velocity(), a.initialVelocity(),
                "declared initial velocity must equal the first sample velocity");
    }

    @Test void verifierRejectsDeclaredRestWithNonZeroSample() {
        CollisionWorld w = world(new Phase21Fixture.Env().floor());
        Action a = new ActionGenerator(PROFILE, w)
                .generate(new Vector3(0.5, F, 0.5), new Vector3(0.5, F, 2.0), false).action();
        assertNotNull(a);
        // Phase-21 code declares ZERO while the last sample has non-zero horizontal velocity:
        // the verifier must reject such an inconsistent action.
        ActionTrajectoryVerifier.Result vr = new ActionTrajectoryVerifier(w, PROFILE).verify(a);
        assertEquals(ActionTrajectoryVerifier.Status.VALID, vr.status(),
                "with the P0 fix the generator must produce a genuinely resting action; verifier said: " + vr.reason());
        assertEquals(a.terminalVelocity(), a.trajectory().end().velocity(), "declared terminal velocity mismatch");
    }
}
