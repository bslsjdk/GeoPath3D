package io.geopath3d.api;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class ApiTest {
    private static MovementProfile p() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1.0).build();
    }

    @Test void facadeDirectAndPlanAndValidate() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), AABB.of(-10, -2, -10, 10, 10, 10));
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        PlannerRequest req = api.request()
                .start(new Vector3(0, 0, 0)).goal(new Vector3(3, 0, 0))
                .profile(p()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.AUTO).build();
        PathResult direct = api.direct(req);
        assertEquals(PathStatus.SUCCESS, direct.status());
        assertTrue(api.validate(direct.path(), env));

        PlannerRequest req2 = api.request()
                .start(new Vector3(0, 0, 0)).goal(new Vector3(4, 0, 0))
                .profile(p()).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).build();
        PathResult planned = api.plan(req2);
        assertEquals(PathStatus.SUCCESS, planned.status());
        assertEquals(Path.ValidationStatus.VALID, planned.path().validationStatus());
    }

    @Test void staleRevisionValidationFails() {
        EnvironmentSnapshot env1 = new EnvironmentSnapshot(1, List.of(), AABB.of(-10, -2, -10, 10, 10, 10));
        EnvironmentSnapshot env2 = new EnvironmentSnapshot(2, List.of(), AABB.of(-10, -2, -10, 10, 10, 10));
        GeoPath3D api = new GeoPath3D();
        PlannerRequest req = api.request().start(new Vector3(0, 0, 0)).goal(new Vector3(1, 0, 0))
                .profile(p()).environment(env1).grid(GridSpec.uniform(Vector3.ZERO, 0.5, env1.worldBounds())).build();
        PathResult r = api.plan(req);
        assertTrue(r.success());
        assertFalse(api.validate(r.path(), env2));
    }
}
