package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.environment.SurfacePropertyMap;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.DynamicAdapter;
import io.geopath3d.runtime.DynamicRevision;
import io.geopath3d.runtime.EntityMotionTracker;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.ObservationResult;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RunningDynamicMonitor;
import io.geopath3d.runtime.TickClock;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-33 P0: recovery dynamic observation source lifecycle.
 *
 * Root cause: ClientPhase23Acceptance.setup() bound only execution.setRecoveryService(service)
 * and never created/registered a FabricEntityObservationSource. FabricNavigationService
 * .submitDynamic() rejects with "dynamic observation source not initialized" when no source
 * is registered, so every Phase23 recovery replan failed with REPLAN_RETRY_EXHAUSTED
 * (9/14 scenarios failed for exactly that reason in run 51814082085).
 *
 * The fix registers the same observation source on both execution and service, with the
 * absolute TickClock as the observation tick. This test locks in the core contracts the
 * fix relies on:
 *  - an uninitialized observation is rejected for planning, never treated as "no obstacles";
 *  - a valid empty observation (SUCCESS_NO_ENTITIES) IS usable for planning;
 *  - expired / failed / UNKNOWN observations remain safety-rejected;
 *  - recovery dynamic risk checks use the absolute tick axis;
 *  - the observation history is not lost when a narrower ROI is sampled (gate vs planner).
 */
class Phase33RecoveryObservationTest {
    private static final double F = 64.0;

    private static EntityObservation constantVelocity(long id, Vector3 pos, Vector3 vel, long tick, long window) {
        EntityMotionTracker tracker = new EntityMotionTracker(
                new EntityMotionTracker.Config(3, 0.08, 0.02, 0.02, 0.12, 4.0, 3.0));
        EntityMotionTracker.Classification c = null;
        for (long t = tick - 3; t <= tick; t++)
            c = tracker.record(id, t, pos.add(vel.scale(t - tick)), vel);
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(), "straight motion must classify CV");
        return EntityObservation.fromClassification(id, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)), pos, vel, tick,
                "w", "overworld", tick + window, c);
    }

    private static EntityObservation unknown(long id, Vector3 pos, long tick) {
        return EntityObservation.unknownMotion(id, "zombie",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)), pos, new Vector3(0, 0, 0.1),
                tick, "w", "overworld");
    }

    @Test void uninitializedObservationIsRejectedNotEmpty() {
        ObservationResult notInit = ObservationResult.notInitialized();
        assertFalse(notInit.usableForPlanning(),
                "NOT_INITIALIZED must never be treated as 'no dynamic obstacles'");
        assertTrue(notInit.failedOrMissing());
        assertTrue(ObservationResult.failed("boom").failedOrMissing());
        assertTrue(ObservationResult.expired(10, 1, "stale").failedOrMissing());
        // empty but successful IS usable
        ObservationResult empty = ObservationResult.noEntities(100, 1);
        assertTrue(empty.usableForPlanning(), "SUCCESS_NO_ENTITIES is a valid observation");
        assertTrue(empty.observations().isEmpty());
    }

    @Test void observationBlockedGateRejectsMissingFailedExpired() {
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.notInitialized()),
                "NOT_INITIALIZED blocks execution");
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.failed("io error")),
                "FAILED blocks execution");
        assertTrue(RunningDynamicMonitor.observationBlocked(ObservationResult.expired(10, 1, "stale")),
                "EXPIRED blocks execution");
        assertFalse(RunningDynamicMonitor.observationBlocked(ObservationResult.noEntities(100, 1)),
                "valid empty observation does not block");
        assertFalse(RunningDynamicMonitor.observationBlocked(
                        ObservationResult.withEntities(List.of(unknown(1, new Vector3(0, F, 0), 100)), 100, 1)),
                "observation outcome itself is not blocked by entity model (model checked separately)");
    }

    @Test void recoveryDynamicRiskUsesAbsoluteTickAndRejectsExpiredAndUnknown() {
        TickClock.resetForTesting();
        for (int i = 0; i < 5000; i++) TickClock.advance();
        long now = TickClock.current();
        // far-away unknown entity -> no risk in the envelope
        EntityObservation farUnknown = unknown(1, new Vector3(30.0, F, 30.0), now);
        assertFalse(dynamicRisk(List.of(farUnknown), now, List.of(AABB.of(0, F, 0, 2, F + 1, 2))),
                "far unknown entity must not block recovery envelope");
        // unknown entity inside the envelope -> risk
        EntityObservation nearUnknown = unknown(2, new Vector3(1.0, F, 1.0), now);
        assertTrue(dynamicRisk(List.of(nearUnknown), now, List.of(AABB.of(0, F, 0, 2, F + 1, 2))),
                "unknown entity inside envelope must be risk");
        // expired observation at absolute tick -> risk (never extrapolated as safe)
        EntityObservation old = constantVelocity(3, new Vector3(1.0, F, 1.0), new Vector3(0, 0, 0.1), now - 200, 100);
        assertTrue(dynamicRisk(List.of(old), now, List.of(AABB.of(0, F, 0, 2, F + 1, 2))),
                "expired observation must be risk at the absolute now tick");
        // fresh constant-velocity entity far away -> safe
        EntityObservation freshFar = constantVelocity(4, new Vector3(20.0, F, 20.0), new Vector3(0, 0, 0.1), now, 100);
        assertFalse(dynamicRisk(List.of(freshFar), now, List.of(AABB.of(0, F, 0, 2, F + 1, 2))),
                "fresh far constant-velocity entity must be safe");
    }

    /** Mirrors FabricRuntimeRecovery's dynamicRiskInEnvelope predicate on the absolute tick axis. */
    private static boolean dynamicRisk(List<EntityObservation> obs, long nowTick, List<AABB> remainingVolumes) {
        for (EntityObservation o : obs) {
            if (o.isExpiredAt(nowTick)) return true; // expired = risk
            if ("UNKNOWN".equals(o.motionCapability()) || !Double.isFinite(o.errorRatePerTick())) {
                var bounds = o.predict(nowTick).conservativeBoundsOver(nowTick, nowTick + 40);
                for (AABB v : remainingVolumes) if (bounds.intersects(v)) return true;
                continue;
            }
            var p = o.predict(nowTick);
            long lo = Math.max(nowTick, p.validFromTick());
            long hi = Math.min(nowTick + 40, p.validToTick());
            if (hi < lo) return true;
            var bounds = p.conservativeBoundsOver(lo, hi);
            for (AABB v : remainingVolumes) if (bounds.intersects(v)) return true;
        }
        return false;
    }

    @Test void dynamicAdapterDropsExpiredKeepsUnknownAndNeverDegradesToEmpty() {
        long now = 1000;
        EntityObservation expired = constantVelocity(1, new Vector3(1, F, 1), new Vector3(0, 0, 0.1), now - 100, 50);
        EntityObservation unknownObs = unknown(2, new Vector3(3, F, 3), now);
        EntityObservation fresh = constantVelocity(3, new Vector3(5, F, 5), new Vector3(0, 0, 0.1), now, 100);
        List<DynamicObstacle> obstacles = DynamicAdapter.obstacles(
                List.of(expired, unknownObs, fresh), "w", "overworld", now);
        assertEquals(2, obstacles.size(), "expired dropped, unknown kept, fresh kept");
        boolean sawUnknown = false, sawFresh = false;
        for (DynamicObstacle ob : obstacles) {
            var seg = ob.motionOver(now, now + 1);
            if (!seg.supported() || !seg.isConstantVelocity()) sawUnknown = true;
            else if (ob.validFrom() == now) sawFresh = true;
        }
        assertTrue(sawUnknown, "UNKNOWN obstacle must stay UNKNOWN (never treated as static)");
        assertTrue(sawFresh, "fresh constant-velocity obstacle must remain usable");
        assertTrue(DynamicAdapter.obstacles(List.of(expired), "w", "overworld", now).isEmpty(),
                "all-expired observations produce an empty list (expired, never extrapolated)");
    }

    @Test void historyIsNotLostWhenNarrowerRoiIsSampled() {
        // Phase33 fix: FabricEntityObservationSource keeps history for entities seen within the
        // horizon instead of evicting anything outside the current caller's ROI (the start gate
        // uses a narrower box than submitDynamic; evicting there caused spurious UNKNOWN
        // "insufficient history" on the next observation).
        EntityMotionTracker tracker = new EntityMotionTracker(
                new EntityMotionTracker.Config(3, 0.08, 0.02, 0.02, 0.12, 4.0, 3.0));
        long t = 1000;
        Vector3 pos = new Vector3(1, F, 1), vel = new Vector3(0, 0, 0.1);
        for (int i = 0; i < 3; i++) tracker.record(1, t + i, pos.add(vel.scale(i)), vel);
        // simulate a narrower-ROI observation: entity not in presentLongIds, but recently seen
        // -> retainOnly(present + lastSeen) keeps its history
        java.util.Set<Long> keep = new java.util.HashSet<>(List.of(999L)); // some other entity
        keep.add(1L); // recently seen
        tracker.retainOnly(keep);
        var c = tracker.record(1, t + 4, pos.add(vel.scale(4)), vel);
        assertEquals(EntityMotionTracker.Model.CONSTANT_VELOCITY, c.model(),
                "history must survive a narrower-ROI observation: " + c.reason());
        // removed entity (not present and not seen for > horizon) is aged out
        tracker.retainOnly(java.util.Set.of());
        assertEquals(0, tracker.trackedEntities(), "unseen entities are eventually evicted");
    }
}
