package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-7: 100 fixed-seed random differential tests (A* / Dijkstra / TimeAware). */
class RandomDifferentialTest {
    private static final AABB B = AABB.of(0, -2, 0, 16, 8, 16);
    private static final long SEED = 20261221L;
    private static MovementProfile prof() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).build();
    }
    private static CollisionObject box(long id,double a,double b,double c,double d,double e,double f){
        return new CollisionObject(id,new BoxShape(AABB.of(a,b,c,d,e,f)),Transform3D.IDENTITY);
    }
    private static PathResult plan(EnvironmentSnapshot env, Vector3 s, Vector3 g, SearchAlgorithm alg) {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        return api.plan(api.request().start(s).goal(g).profile(prof()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 1.0, B)).algorithm(alg).build());
    }

    /** 100 fixed-seed scenes: A* and Dijkstra must agree on reachability and cost. */
    @Test void astarMatchesDijkstraOn100RandomScenes() {
        Random rnd = new Random(SEED);
        int comparable = 0;
        for (int trial = 0; trial < 100; trial++) {
            List<CollisionObject> obs = new ArrayList<>();
            long id = 1;
            int n = 2 + rnd.nextInt(8);
            for (int i = 0; i < n; i++) {
                int x = 2 + rnd.nextInt(11), z = 2 + rnd.nextInt(11);
                double ox = x + rnd.nextDouble() * 0.5, oz = z + rnd.nextDouble() * 0.5;
                obs.add(box(id++, ox, 0, oz, ox + 0.8, 1 + rnd.nextInt(2), oz + 0.8));
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
            Vector3 s = new Vector3(1, 0, 1), g = new Vector3(14, 0, 14);
            PathResult a = plan(env, s, g, SearchAlgorithm.ASTAR);
            PathResult d = plan(env, s, g, SearchAlgorithm.DIJKSTRA);
            assertEquals(a.status() == PathStatus.SUCCESS, d.status() == PathStatus.SUCCESS,
                    "trial " + trial + " reachability mismatch: A*=" + a.status() + " D=" + d.status());
            if (a.success()) {
                assertEquals(d.path().totalLength(), a.path().totalLength(), 1e-6,
                        "trial " + trial + " cost mismatch");
                assertEquals(Path.ValidationStatus.VALID, a.path().validationStatus());
                comparable++;
            }
        }
        assertTrue(comparable > 0, "expected some comparable scenes");
    }

    /** 100 fixed-seed scenes: TimeAware path (if success) must be collision-valid and reachable. */
    @Test void timeAwareNeverReturnsInvalidPathOn100Scenes() {
        Random rnd = new Random(SEED + 1);
        int successes = 0;
        for (int trial = 0; trial < 100; trial++) {
            List<CollisionObject> obs = new ArrayList<>();
            long id = 1;
            int n = 2 + rnd.nextInt(8);
            for (int i = 0; i < n; i++) {
                int x = 2 + rnd.nextInt(11), z = 2 + rnd.nextInt(11);
                double ox = x + rnd.nextDouble() * 0.5, oz = z + rnd.nextDouble() * 0.5;
                obs.add(box(id++, ox, 0, oz, ox + 0.8, 2, oz + 0.8));
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(1, obs, B);
            Vector3 s = new Vector3(1, 0, 1), g = new Vector3(14, 0, 14);
            var geo = plan(env, s, g, SearchAlgorithm.ASTAR);
            TimeAwarePlanner tp = new TimeAwarePlanner(GridSpec.uniform(Vector3.ZERO, 1.0, B),
                    VelocityProfile.defaults(), 0.0, 5000);
            var time = tp.plan(prof(), env, s, g);
            if (time.success()) {
                assertEquals(Path.ValidationStatus.VALID, time.path().validationStatus(),
                        "trial " + trial + " TimeAware returned invalid path");
                assertTrue(time.time() >= s.distance(g) / VelocityProfile.defaults().maxSpeed() - 1e-9,
                        "trial " + trial + " heuristic overestimate");
                successes++;
            } else {
                assertNull(time.path(), "trial " + trial + " failure must not carry a path");
            }
            // If geometric search found a path, time-aware should also find one in this open grid
            if (geo.success()) {
                assertTrue(time.success(), "trial " + trial + " TimeAware failed while A* succeeded");
            }
        }
        assertTrue(successes > 0);
    }
}
