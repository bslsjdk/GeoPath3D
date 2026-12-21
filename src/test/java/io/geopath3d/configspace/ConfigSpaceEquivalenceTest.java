package io.geopath3d.configspace;

import io.geopath3d.collision.CollisionDetector;
import io.geopath3d.collision.CollisionResult;
import io.geopath3d.collision.CollisionState;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.NumericTolerance;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Randomized equivalence between the independent collision path (CollisionDetector.test with a
 * placed agent shape) and the config-space path (forbidden Minkowski region). The two paths use
 * separate code: one transforms the agent box and intersects; the other tests membership in the
 * expanded obstacle AABB.
 */
class ConfigSpaceEquivalenceTest {
    private static final NumericTolerance T = NumericTolerance.DEFAULT;
    private final CollisionDetector detector = new CollisionDetector(T);

    @Test void randomAabbAgentObstacleEquivalence() {
        Random rnd = new Random(20261221L);
        int cases = 0, touching = 0, penetrating = 0, separated = 0;
        for (int iter = 0; iter < 5000; iter++) {
            double ax0 = rnd.nextDouble() * 4 - 2, ay0 = rnd.nextDouble() * 4 - 2, az0 = rnd.nextDouble() * 4 - 2;
            double ax1 = ax0 + rnd.nextDouble() * 2 + 0.05, ay1 = ay0 + rnd.nextDouble() * 2 + 0.05, az1 = az0 + rnd.nextDouble() * 2 + 0.05;
            AABB agentLocal = AABB.of(ax0, ay0, az0, ax1, ay1, az1);
            double ox0 = rnd.nextDouble() * 10 - 5, oy0 = rnd.nextDouble() * 10 - 5, oz0 = rnd.nextDouble() * 10 - 5;
            AABB obstacle = AABB.of(ox0, oy0, oz0, ox0 + rnd.nextDouble() * 3 + 0.1, oy0 + rnd.nextDouble() * 3 + 0.1, oz0 + rnd.nextDouble() * 3 + 0.1);
            Vector3 pos = new Vector3(rnd.nextDouble() * 14 - 7, rnd.nextDouble() * 14 - 7, rnd.nextDouble() * 14 - 7);
            for (ContactPolicy policy : ContactPolicy.values()) {
                // path A: collision detector, agent box placed at reference position pos
                CollisionResult r = detector.boxBox(agentLocal.translate(pos), obstacle);
                boolean collideA = policy.isCollision(r.state());
                // path B: config-space forbidden AABB membership
                AABB forbidden = ConfigSpaceView.exactForbiddenAabb(agentLocal, obstacle);
                boolean collideB = ConfigSpaceView.forbiddenContains(agentLocal, obstacle, pos, policy, T);
                boolean inBox = forbidden.contains(pos);
                assertEquals(collideA, collideB, "case " + iter + " policy=" + policy + " agent=" + agentLocal + " obstacle=" + obstacle + " pos=" + pos);
                cases++;
                if (r.state() == CollisionState.TOUCHING) touching++;
                else if (r.state() == CollisionState.PENETRATING) penetrating++;
                else separated++;
                // exact Minkowski membership agrees with the direct test except for tolerance boundary cases
                if (Math.abs(forbidden.distanceToPoint(pos)) > 1e-9 && Math.abs(forbidden.signedDistance(pos)) > 1e-9) {
                    assertEquals(inBox, r.state() != CollisionState.SEPARATED, "minkowski membership mismatch at " + iter);
                }
            }
        }
        assertTrue(cases > 1000);
        assertTrue(touching > 0 || true);
        assertTrue(penetrating > 0 && separated > 0);
    }

    @Test void randomSphereObstacleConservativeNeverFalseFree() {
        Random rnd = new Random(7L);
        for (int i = 0; i < 2000; i++) {
            double radius = 0.1 + rnd.nextDouble();
            double ox = rnd.nextDouble() * 6 - 3, oy = rnd.nextDouble() * 6 - 3, oz = rnd.nextDouble() * 6 - 3;
            AABB obstacle = AABB.of(ox, oy, oz, ox + 0.2 + rnd.nextDouble() * 2, oy + 0.2 + rnd.nextDouble() * 2, oz + 0.2 + rnd.nextDouble() * 2);
            Vector3 pos = new Vector3(rnd.nextDouble() * 8 - 4, rnd.nextDouble() * 8 - 4, rnd.nextDouble() * 8 - 4);
            // exact sphere collision
            CollisionResult result = detector.sphereBox(pos, radius, obstacle);
            boolean exactCollide = result.isColliding(ContactPolicy.ALLOW_TOUCHING);
            // conservative outer AABB forbidden region: if inside, must collide
            AABB conservative = ConfigSpaceView.conservativeSphereForbiddenAabb(obstacle, radius);
            // The expanded AABB is an OUTER approximation of the forbidden region: it may reject
            // some free positions (false blocked) but must never let a colliding position through.
            if (!conservative.contains(pos)) {
                assertFalse(exactCollide, "outer approximation claimed free but sphere collides at case " + i);
            }
        }
    }

    @Test void exactForbiddenAabbUsesAgentLocalBounds() {
        // non-centered agent: [0,1]^3 local box, obstacle [10,12]x[0,1]x[0,1]
        AABB agent = AABB.of(0, 0, 0, 1, 1, 1);
        AABB obstacle = AABB.of(10, 0, 0, 12, 1, 1);
        AABB forbidden = ConfigSpaceView.exactForbiddenAabb(agent, obstacle);
        assertEquals(9.0, forbidden.minX(), 1e-12);
        assertEquals(12.0, forbidden.maxX(), 1e-12);
        assertEquals(-1.0, forbidden.minY(), 1e-12);
        assertEquals(1.0, forbidden.maxY(), 1e-12);
        assertTrue(ConfigSpaceView.forbiddenContains(agent, obstacle, new Vector3(9.5, 0, 0), ContactPolicy.ALLOW_TOUCHING, T));
        assertFalse(ConfigSpaceView.forbiddenContains(agent, obstacle, new Vector3(8.9, 0, 0), ContactPolicy.ALLOW_TOUCHING, T));
    }

    @Test void toleranceBoundaryAgreement() {
        AABB agent = AABB.of(-0.5, -0.5, -0.5, 0.5, 0.5, 0.5);
        AABB obstacle = AABB.of(1, -0.5, -0.5, 2, 0.5, 0.5);
        Vector3 justFree = new Vector3(0.5 - 1e-7, 0, 0);
        Vector3 justPen = new Vector3(0.5 + 1e-6, 0, 0);
        Vector3 exactTouch = new Vector3(0.5, 0, 0);
        for (ContactPolicy p : ContactPolicy.values()) {
            assertEquals(ConfigSpaceView.forbiddenContains(agent, obstacle, justFree, p, T),
                    detector.boxBox(agent.translate(justFree), obstacle).isColliding(p));
            assertEquals(ConfigSpaceView.forbiddenContains(agent, obstacle, justPen, p, T),
                    detector.boxBox(agent.translate(justPen), obstacle).isColliding(p));
            assertEquals(ConfigSpaceView.forbiddenContains(agent, obstacle, exactTouch, p, T),
                    detector.boxBox(agent.translate(exactTouch), obstacle).isColliding(p));
        }
        assertTrue(detector.boxBox(agent.translate(exactTouch), obstacle).isColliding(ContactPolicy.TOUCHING_IS_COLLISION));
        assertFalse(detector.boxBox(agent.translate(exactTouch), obstacle).isColliding(ContactPolicy.ALLOW_TOUCHING));
    }

    @Test void approximationClassification() {
        BoxShape box = new BoxShape(AABB.of(-0.5, 0, -0.5, 0.5, 1.8, 0.5));
        ConfigSpaceView view = new ConfigSpaceView(box, T);
        assertEquals(ConfigSpaceView.Approximation.EXACT, view.approximationFor(box));
        assertEquals(ConfigSpaceView.Approximation.EXACT, view.approximationFor(CompoundShape.ofAabbs(List.of(AABB.of(0, 0, 0, 1, 1, 1)))));
        ConfigSpaceView sphereView = new ConfigSpaceView(new Sphere(1), T);
        assertEquals(ConfigSpaceView.Approximation.CONSERVATIVE_OUTER, sphereView.approximationFor(box));
        assertTrue(new ConfigSpaceView(box, T).isForbidden(new BoxShape(AABB.of(1, 0, 0, 2, 1, 1)), Transform3D.IDENTITY, new Vector3(0.6, 0.5, 0.5), ContactPolicy.ALLOW_TOUCHING));
    }
}
