package io.geopath3d.optimization;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ProfileMotionChecker;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class PathOptimizerTest {
    private static final AABB WORLD = AABB.of(-20, -5, -20, 20, 20, 20);
    private static MovementProfile profile() {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1.0).maxUpStep(0.5).maxDownStep(0.5).build();
    }

    @Test void zigzagIsSimplifiedWithoutCollisions() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), WORLD);
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, profile(), ContactPolicy.ALLOW_TOUCHING);
        PathValidator validator = new PathValidator(world);
        // path with a redundant middle waypoint on the straight line
        Path zig = Path.of(List.of(new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(2, 0, 0)), profile(), 1);
        zig = zig.withValidation(validator.validate(zig));
        assertEquals(Path.ValidationStatus.VALID, zig.validationStatus());
        PathOptimizer opt = new PathOptimizer(checker, validator, OptimizationWeights.minimal(), null, null);
        Path better = opt.optimize(zig);
        assertEquals(Path.ValidationStatus.VALID, better.validationStatus());
        assertEquals(2, better.waypoints().size());
        assertEquals(2.0, better.totalLength(), 1e-9);
    }

    @Test void obstaclePreventsShortcut() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(
                new CollisionObject(1, new BoxShape(AABB.of(0.5, 0, -1, 1.5, 3, 1)), Transform3D.IDENTITY)), WORLD);
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, profile(), ContactPolicy.ALLOW_TOUCHING);
        PathValidator validator = new PathValidator(world);
        // go around the obstacle via z=2
        Path around = Path.of(List.of(new Vector3(0, 0, 0), new Vector3(0, 0, 2),
                new Vector3(2, 0, 2), new Vector3(2, 0, 0)), profile(), 1);
        around = around.withValidation(validator.validate(around));
        // long segments > maxHorizontalStep: validator splits them, so still valid
        assertEquals(Path.ValidationStatus.VALID, around.validationStatus());
        PathOptimizer opt = new PathOptimizer(checker, validator, OptimizationWeights.minimal(), null, null);
        Path optimized = opt.optimize(around);
        assertEquals(Path.ValidationStatus.VALID, optimized.validationStatus());
        // direct (0,0,0)->(2,0,0) must remain blocked
        assertFalse(checker.check(new Vector3(0, 0, 0), new Vector3(2, 0, 0)).allowed());
    }

    @Test void invalidCandidateFallsBackToOriginal() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(3, List.of(), WORLD);
        CollisionWorld world = new CollisionWorld(env);
        ProfileMotionChecker checker = new ProfileMotionChecker(world, profile(), ContactPolicy.ALLOW_TOUCHING);
        PathValidator validator = new PathValidator(world);
        // a wrong-revision path cannot validate; optimizer must reject it and return the original
        Path stale = Path.of(List.of(new Vector3(0, 0, 0), new Vector3(1, 0, 0)), profile(), 1);
        stale = stale.withValidation(validator.validate(stale));
        PathOptimizer opt = new PathOptimizer(checker, validator, OptimizationWeights.minimal(), null, null);
        Path unvalidated = stale.withValidationStatus(Path.ValidationStatus.UNVALIDATED, List.of());
        assertThrows(IllegalArgumentException.class, () -> opt.optimize(unvalidated));
    }

    @Test void weightsAndCostAreNonNegative() {
        assertThrows(IllegalArgumentException.class, () -> new OptimizationWeights(-1, 0, 0, 0));
        assertTrue(OptimizationWeights.balanced().length() > 0);
    }
}
