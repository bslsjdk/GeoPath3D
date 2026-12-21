package io.geopath3d.regression;

import io.geopath3d.math.Vector3;
import io.geopath3d.geometry.AABB;
import io.geopath3d.motion.*;
import io.geopath3d.support.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-5: motion state machine with variable time steps and swept landing. */
class MotionStateTest {
    private static final double G = 9.8;
    private static final SurfaceProvider FLOOR = s -> List.of(new BoxTopSurface(AABB.of(-5, -1, -5, 5, 0, 5)));
    private static final SurfaceProvider THIN = s -> List.of(new BoxTopSurface(AABB.of(-5, -0.02, -5, 5, 0, 5)));

    @Test void startsGroundedStaysGroundedSmallStep() {
        MotionStateMachine sm = new MotionStateMachine(G, FLOOR);
        MotionBody b = new MotionBody(new Vector3(0, 0, 0), Vector3.ZERO, MotionState.GROUNDED);
        for (int i = 0; i < 100; i++) sm.step(b, 1.0 / 60, 0, 0.3);
        assertEquals(MotionState.GROUNDED, b.state());
        assertEquals(0, b.position().y(), 1e-9);
    }

    @Test void bigStepDoesNotFallThroughFloor() {
        MotionStateMachine sm = new MotionStateMachine(G, THIN);
        MotionBody b = new MotionBody(new Vector3(0, 0, 0), Vector3.ZERO, MotionState.GROUNDED);
        for (int i = 0; i < 10; i++) sm.step(b, 0.5, 0, 0.3); // huge dt
        assertEquals(MotionState.GROUNDED, b.state(), "must stay grounded on thin floor");
        assertEquals(0, b.position().y(), 1e-9);
    }

    @Test void irregularTimeStepsDoNotFlicker() {
        MotionStateMachine sm = new MotionStateMachine(G, FLOOR);
        MotionBody b = new MotionBody(new Vector3(0, 0, 0), Vector3.ZERO, MotionState.GROUNDED);
        double[] dts = {1.0/30, 1.0/144, 1.0/60, 0.1, 1.0/240, 0.05};
        int flips = 0;
        MotionState prev = b.state();
        for (int i = 0; i < 600; i++) {
            sm.step(b, dts[i % dts.length], 0, 0.3);
            if (b.state() != prev) flips++;
            prev = b.state();
        }
        assertEquals(0, flips, "grounded must not flicker with irregular dt");
    }

    @Test void jumpArcReturnsToGround() {
        MotionStateMachine sm = new MotionStateMachine(G, FLOOR);
        // jump: external impulse sets +vy and transitions to AIRBORNE
        MotionBody b = new MotionBody(new Vector3(0, 0, 0), new Vector3(0, 5, 0), MotionState.AIRBORNE);
        int steps = 0;
        double maxY = 0;
        while (b.state() == MotionState.AIRBORNE && steps < 500) {
            sm.step(b, 1.0/120, 0, 0.3);
            maxY = Math.max(maxY, b.position().y());
            steps++;
        }
        assertEquals(MotionState.GROUNDED, b.state(), "jump must land");
        assertTrue(maxY > 1.0, "jump must rise, maxY=" + maxY);
        assertEquals(0, b.position().y(), 1e-6);
    }

    @Test void fastFallAcrossThinSurfaceIsCaught() {
        MotionStateMachine sm = new MotionStateMachine(G, THIN);
        // start well above, high downward velocity, huge dt -> would tunnel without sweep
        MotionBody b = new MotionBody(new Vector3(0, 5, 0), new Vector3(0, -50, 0), MotionState.AIRBORNE);
        sm.step(b, 0.2, 0, 0.3); // travels ~10 units in one step, crosses y=0
        assertEquals(MotionState.GROUNDED, b.state(), "swept landing must catch thin surface");
        assertEquals(0, b.position().y(), 1e-6);
    }

    @Test void leavingEdgeBecomesAirborne() {
        MotionStateMachine sm = new MotionStateMachine(G, FLOOR);
        MotionBody b = new MotionBody(new Vector3(4.9, 0, 0), Vector3.ZERO, MotionState.GROUNDED);
        sm.step(b, 1.0/60, 0, 0.3); // footprint extends past x=5 -> no support
        // actually footprint [4.6,5.2] still overlaps floor to x=5, so still grounded
        assertEquals(MotionState.GROUNDED, b.state());
        b = new MotionBody(new Vector3(6, 0, 0), Vector3.ZERO, MotionState.GROUNDED);
        sm.step(b, 1.0/60, 0, 0.3);
        assertEquals(MotionState.AIRBORNE, b.state(), "beyond edge must become airborne");
    }
}
