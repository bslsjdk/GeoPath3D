package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.ActionMotionChecker;
import io.geopath3d.action.ActionOptimization;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-22: action cache correctness. Successful and failed edges are cached only for one
 * planning request / snapshot revision; a changed snapshot never reuses a stale result. The
 * candidate filter must not remove any reachable edge (same reachability as the unfiltered
 * baseline on the tested worlds).
 */
class Phase22CacheTest {
    private static final double F = Phase21Fixture.FLOOR_TOP;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();
    private static final MovementProfile PROFILE = Phase21Fixture.profile(P);

    @AfterEach void reset() { ActionOptimization.setBaseline(false); }

    @Test void successfulEdgeIsCachedWithinRequest() {
        CollisionWorld w = new Phase21Fixture.Env().floor().world();
        ActionMotionChecker c = new ActionMotionChecker(w, PROFILE);
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(0.5, F, 2.0);
        var first = c.check(from, to);
        assertTrue(first.allowed());
        assertNotNull(first.action());
        var second = c.check(from, to);
        assertTrue(second.allowed());
        assertEquals(first.cost(), second.cost());
        assertEquals(first.action(), second.action());
        assertTrue(c.stats().successCacheHits() >= 1, "the second check must hit the success cache");
        assertEquals(1, c.stats().acceptedEdges(), "only one real generation");
        // checkAction (used by the planner) hits the success cache as well
        var third = c.checkAction(from, to);
        assertNotNull(third);
        assertEquals(first.action(), third);
        assertTrue(c.stats().successCacheHits() >= 2);
    }

    /** A target that cannot be reached: inside a solid block, or far beyond any support. */
    private static CollisionWorld impossible() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        // solid pillar at the target cell: no action can end inside it
        env.box(-1, F, 1.5, 2, F + 3, 2.5);
        return env.world();
    }

    @Test void failedEdgeIsCachedAndNotRegenerated() {
        CollisionWorld w = impossible();
        ActionMotionChecker c = new ActionMotionChecker(w, PROFILE);
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(0.5, F, 2.0);
        var first = c.check(from, to);
        assertFalse(first.allowed(), "the target cell is inside a pillar");
        long generatedAfterFirst = c.stats().walkAttempts() + c.stats().jumpAttempts() + c.stats().fallAttempts();
        var second = c.check(from, to);
        assertFalse(second.allowed());
        assertEquals(first.reason(), second.reason());
        assertEquals(1, c.stats().failureCacheHits(), "the second check must hit the failure cache");
        long generatedAfterSecond = c.stats().walkAttempts() + c.stats().jumpAttempts() + c.stats().fallAttempts();
        assertEquals(generatedAfterFirst, generatedAfterSecond, "no new simulation for the cached failure");
        assertNull(c.checkAction(from, to), "checkAction shares the failure cache");
        assertEquals(2, c.stats().failureCacheHits());
    }

    @Test void cacheIsBoundToSnapshotRevision() {
        Phase21Fixture.Env blockedEnv = new Phase21Fixture.Env().floor();
        blockedEnv.box(-1, F, 1.5, 2, F + 3, 2.5);
        CollisionWorld blocked = blockedEnv.world();
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(0.5, F, 2.0);
        ActionMotionChecker c1 = new ActionMotionChecker(blocked, PROFILE);
        assertFalse(c1.check(from, to).allowed());
        assertTrue(c1.stats().failureCacheHits() == 0);
        // same geometry, new snapshot revision: a fresh checker must not reuse the old failure
        EnvironmentSnapshot snap2 = new EnvironmentSnapshot(2, blockedEnv.objects, AABB.of(-32, -16, -32, 32, 128, 32));
        CollisionWorld w2 = new CollisionWorld(snap2);
        ActionMotionChecker c2 = new ActionMotionChecker(w2, PROFILE);
        assertEquals(2, c2.snapshotRevision());
        assertNotEquals(c1.snapshotRevision(), c2.snapshotRevision());
        var r2 = c2.check(from, to);
        assertFalse(r2.allowed());
        assertEquals(0, c2.stats().failureCacheHits(), "a new snapshot revision must not reuse the old cache entry");
        // and the old checker's key includes its own revision
        assertNotEquals(1, c2.snapshotRevision());
    }

    @Test void changedSnapshotCanTurnFailureIntoSuccess() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-1, F, 1.5, 2, F + 3, 2.5);
        CollisionWorld blocked = env.world();
        Vector3 from = new Vector3(0.5, F, 0.5), to = new Vector3(0.5, F, 2.0);
        assertFalse(new ActionMotionChecker(blocked, PROFILE).check(from, to).allowed());
        // the obstacle is removed in a new snapshot
        Phase21Fixture.Env openEnv = new Phase21Fixture.Env().floor();
        CollisionWorld open = new CollisionWorld(new EnvironmentSnapshot(2, openEnv.objects,
                AABB.of(-32, -16, -32, 32, 128, 32)));
        var r = new ActionMotionChecker(open, PROFILE).check(from, to);
        assertTrue(r.allowed(), "after the obstacle is removed the edge must become valid");
    }

    @Test void candidateFilterMatchesUnfilteredReachability() {
        Phase21Fixture.Env env = new Phase21Fixture.Env().floor();
        env.box(-2, F, 1, 2, F + 0.5, 2);
        env.box(-2, F, 2, 2, F + 1.0, 3);
        env.box(-2, F, 3, 2, F + 1.5, 4);
        CollisionWorld w = env.world();
        Vector3 from = new Vector3(0.5, F, 0.5);
        Vector3[] targets = {
                new Vector3(0.5, F, 1.5), new Vector3(0.5, F + 0.5, 1.5),
                new Vector3(0.5, F + 1.0, 2.5), new Vector3(0.5, F + 1.5, 3.5),
                new Vector3(0.5, F + 3.0, 2.5)};
        for (Vector3 to : targets) {
            ActionOptimization.setBaseline(true);
            ActionGenerator.Result base = new ActionGenerator(PROFILE, w).generate(from, to, true);
            ActionOptimization.setBaseline(false);
            ActionGenerator.Result opt = new ActionGenerator(PROFILE, w).generate(from, to, true);
            assertEquals(base.ok(), opt.ok(), "filter changed reachability for " + to + ": base=" + base.reason()
                    + " opt=" + opt.reason());
            if (base.ok() && opt.ok()) {
                assertEquals(base.action().kind(), opt.action().kind(), "same action kind for " + to);
                assertEquals(base.action().end(), opt.action().end(), "same real end for " + to);
                assertEquals(base.action().ticks(), opt.action().ticks(), "same tick count for " + to);
            }
        }
    }
}
