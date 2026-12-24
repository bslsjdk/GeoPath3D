package io.geopath3d.regression;

import io.geopath3d.action.Action;
import io.geopath3d.action.ActionGenerator;
import io.geopath3d.action.JumpDynamics;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.action.SnapshotMotionQuery;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.dynamic.ConstantVelocityObstacle;
import io.geopath3d.dynamic.DynamicObstacle;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Sphere;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.TemporalActionValidator;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * PHASE-25 red tests: the action trajectory dynamic validator must
 *  - prove NO collision for a walk that crosses a path AFTER the obstacle has left (temporal);
 *  - prove COLLISION for the same geometry with a different DEPARTURE TICK (same path, different
 *    time -> different result; this is the core time-state requirement);
 *  - reject outside-window intervals as UNSUPPORTED (never pass);
 *  - reject UNKNOWN motion (never treated as static);
 *  - include prediction error inflation (near-miss with big error -> UNSUPPORTED or COLLISION,
 *    never silent pass).
 */
class Phase25TemporalValidatorTest {
    private static final double F = 64.0;
    private static final MotionParameters P = MotionParameters.minecraftDefaults();

    private static EnvironmentSnapshot floor() {
        java.util.List<io.geopath3d.environment.CollisionObject> objs = new java.util.ArrayList<>();
        java.util.Map<Long, io.geopath3d.environment.SurfaceProperties> surf = new java.util.LinkedHashMap<>();
        for (int x = -16; x <= 16; x++)
            for (int z = -16; z <= 16; z++) {
                objs.add(new io.geopath3d.environment.CollisionObject(1000L + x * 40 + z,
                        new BoxShape(AABB.of(x, 63, z, x + 1, 64, z + 1)), Transform3D.IDENTITY));
                surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, 63, z),
                        io.geopath3d.environment.SurfaceProperties.defaultSurface());
                for (int y = 64; y <= 78; y++)
                    surf.put(io.geopath3d.environment.SurfacePropertyMap.pack(x, y, z),
                            io.geopath3d.environment.SurfaceProperties.defaultSurface());
            }
        return new EnvironmentSnapshot(1, objs, AABB.of(-16, 63, -16, 17, 80, 16),
                new io.geopath3d.environment.SurfacePropertyMap(surf));
    }

    private static MovementProfile profile(EnvironmentSnapshot snap) {
        return MinecraftPlayerProfiles.fromState(
                PlayerState.ofMinecraftFeet(0.5, F, 0.5, 0.6, 1.8, true, false, false, false, false, false),
                P, new SnapshotMotionQuery(snap), true);
    }

    private static Action walk(EnvironmentSnapshot snap, Vector3 to) {
        var p = profile(snap);
        return new ActionGenerator(p, new CollisionWorld(snap))
                .generate(new Vector3(0.5, F, 0.5), to, false).action();
    }

    private static DynamicObstacle crossingBox(long id, double z0, double vz, double from, double to) {
        BoxShape shape = new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35));
        return new ConstantVelocityObstacle(id, shape, Transform3D.translation(new Vector3(3.0, F, z0)),
                new Vector3(0, 0, vz), from, to, 0.0);
    }

    @Test void samePathDifferentDepartureTimeHasDifferentVerdict() {
        EnvironmentSnapshot snap = floor();
        Action walk = walk(snap, new Vector3(6.5, F, 0.5));
        assertNotNull(walk);
        var body = profile(snap).collisionShape();
        var validator = new TemporalActionValidator(ContactPolicy.ALLOW_TOUCHING);
        // obstacle crosses the corridor (z=0.5) at x=3 around tick 12-13, moving -z from z=+3
        DynamicObstacle ob = crossingBox(1, 3.0, -0.22, 0, 100);
        // departure at tick 0: player walks 0.5->6.5; obstacle sweeps across his path mid-walk
        var early = validator.validate(walk.trajectory(), body, 0, List.of(ob), 200);
        // departure at tick 40: obstacle long gone from the corridor when the player arrives
        var late = validator.validate(walk.trajectory(), body, 40, List.of(ob), 200);
        System.out.println("early=" + early + " late=" + late);
        assertNotEquals(early.verdict(), late.verdict(),
                "same geometry path with different departure tick must give different dynamic verdict");
        assertEquals(TemporalActionValidator.Verdict.COLLISION_PROVEN, early.verdict());
        assertEquals(TemporalActionValidator.Verdict.NO_COLLISION_PROVEN, late.verdict());
    }

    @Test void outsidePredictionWindowIsUnsupported() {
        EnvironmentSnapshot snap = floor();
        Action walk = walk(snap, new Vector3(6.5, F, 0.5));
        var body = profile(snap).collisionShape();
        var validator = new TemporalActionValidator(ContactPolicy.ALLOW_TOUCHING);
        DynamicObstacle ob = crossingBox(1, 0.0, 0.25, 0, 30); // window ends at tick 30
        var r = validator.validate(walk.trajectory(), body, 20, List.of(ob), 30);
        assertEquals(TemporalActionValidator.Verdict.UNSUPPORTED, r.verdict());
    }

    @Test void unknownMotionNeverPasses() {
        EnvironmentSnapshot snap = floor();
        Action walk = walk(snap, new Vector3(6.5, F, 0.5));
        var body = profile(snap).collisionShape();
        var validator = new TemporalActionValidator(ContactPolicy.ALLOW_TOUCHING);
        var obs = EntityObservation.unknownMotion(9, "wanderer",
                new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                new Vector3(3.0, F, 0.5), new Vector3(0.0, 0, 0.0), 0, "w", "overworld");
        DynamicObstacle ob = asObstacle(obs.predict());
        var r = validator.validate(walk.trajectory(), body, 0, List.of(ob), 100);
        assertEquals(TemporalActionValidator.Verdict.UNSUPPORTED, r.verdict(),
                "UNKNOWN motion must not be treated as static obstacle or empty space");
    }

    private static DynamicObstacle asObstacle(io.geopath3d.runtime.EntityPrediction p) {
        return new DynamicObstacle() {
            @Override public long id() { return p.entityId(); }
            @Override public io.geopath3d.geometry.Shape3D shape() { return p.shape(); }
            @Override public Transform3D transformAt(double t) { return p.transformAt((long) t); }
            @Override public AABB boundsOver(double a, double b) { return p.conservativeBoundsOver((long) a, (long) b); }
            @Override public double validFrom() { return p.validFromTick(); }
            @Override public double validTo() { return p.validToTick(); }
            @Override public double errorAt(double t) { return p.errorAt((long) t); }
            @Override public io.geopath3d.dynamic.MotionSegment motionOver(double a, double b) {
                return p.motionOver((long) a, (long) b);
            }
            @Override public double maxErrorOver(double a, double b) { return p.maxErrorOver((long) a, (long) b); }
        };
    }

    @Test void unknownErrorBoundIsUnsupported() {
        EnvironmentSnapshot snap = floor();
        Action walk = walk(snap, new Vector3(6.5, F, 0.5));
        var body = profile(snap).collisionShape();
        var validator = new TemporalActionValidator(ContactPolicy.ALLOW_TOUCHING);
        // constant velocity but NaN error bound (model claims velocity but cannot bound error)
        DynamicObstacle base = new ConstantVelocityObstacle(2, new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)),
                Transform3D.translation(new Vector3(3.0, F, 0.5)), new Vector3(0, 0, 0), 0, 200, 0.0);
        DynamicObstacle ob = new DynamicObstacle() {
            @Override public long id() { return base.id(); }
            @Override public io.geopath3d.geometry.Shape3D shape() { return base.shape(); }
            @Override public Transform3D transformAt(double t) { return base.transformAt(t); }
            @Override public AABB boundsOver(double a, double b) { return base.boundsOver(a, b); }
            @Override public double validFrom() { return base.validFrom(); }
            @Override public double validTo() { return base.validTo(); }
            @Override public double errorAt(double t) { return Double.NaN; }
            @Override public io.geopath3d.dynamic.MotionSegment motionOver(double a, double b) { return base.motionOver(a, b); }
            @Override public double maxErrorOver(double a, double b) { return Double.NaN; }
        };
        var r = validator.validate(walk.trajectory(), body, 0, List.of(ob), 200);
        assertEquals(TemporalActionValidator.Verdict.UNSUPPORTED, r.verdict(),
                "unknown error bound must be UNSUPPORTED, never a silent pass");
    }

    @Test void nearMissWithLargePredictionErrorInflatesNarrowPhase() {
        EnvironmentSnapshot snap = floor();
        Action walk = walk(snap, new Vector3(6.5, F, 0.5));
        var body = profile(snap).collisionShape();
        var validator = new TemporalActionValidator(ContactPolicy.ALLOW_TOUCHING);
        // obstacle stands just off-path with big growing error; at walk time the error
        // inflation makes it reach into the corridor -> must NOT be a silent pass
        DynamicObstacle ob = new ConstantVelocityObstacle(3, new BoxShape(AABB.of(-0.35, 0, -0.35, 0.35, 1.8, 0.35)),
                Transform3D.translation(new Vector3(4.6, F, 1.4)), new Vector3(0, 0, 0), 0, 300, 0.08);
        var r = validator.validate(walk.trajectory(), body, 0, List.of(ob), 300);
        System.out.println("near-miss verdict=" + r);
        assertTrue(r.verdict() == TemporalActionValidator.Verdict.COLLISION_PROVEN
                        || r.verdict() == TemporalActionValidator.Verdict.UNSUPPORTED
                        || r.verdict() == TemporalActionValidator.Verdict.NUMERICALLY_UNCERTAIN,
                "large error near corridor must not silently pass: " + r.verdict());
    }
}
