package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.*;
import io.geopath3d.support.*;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** PHASE-17: support-surface spatial index vs full-scan reference, plus build-once statistics. */
class Phase17SupportIndexTest {
    private static final AABB WORLD = AABB.of(-64, -8, -64, 64, 40, 64);

    private static MovementProfile profile() {
        return MovementProfile.builder("p", new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3)))
                .maxHorizontalStep(1).maxUpStep(1).maxDownStep(1)
                .requiresGroundSupport(true).groundSupportProbe(0.05).build();
    }

    private static CollisionObject obj(long id, Shape3D shape) {
        return new CollisionObject(id, shape, Transform3D.IDENTITY);
    }

    @Test void buildOncePerSnapshot() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(
                obj(1, new BoxShape(AABB.of(0, 0, 0, 1, 1, 1))),
                obj(2, new BoxShape(AABB.of(2, 0, 2, 3, 1, 3))),
                obj(3, new BoxShape(AABB.of(4, 0, 4, 5, 1, 5)))), WORLD);
        SupportModel.resetStats();
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
        for (int i = 0; i < 100; i++) {
            sm.isSupported(profile(), new Vector3(0.5, 1.0, 0.5));
        }
        assertEquals(1, SupportModel.surfaceListBuilds(), "surface list must be built once per snapshot");
        assertEquals(100, SupportModel.supportQueries());
        assertEquals(100, SupportModel.indexQueries());
        assertTrue(SupportModel.candidatesExamined() < 100 * 3,
                "index must examine only local candidates, not all surfaces each time");
    }

    @Test void sphereHasNoInventedDefaultSupport() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1,
                List.of(obj(1, new Sphere(1.0))), WORLD);
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
        // sphere centered at origin, radius 1: its enclosing AABB top is y=1 but that is not a floor
        assertFalse(sm.isSupported(profile(), new Vector3(0.0, 1.0, 0.0)),
                "a sphere's AABB top must not be treated as a support surface");
        assertEquals(0, SupportModel.deriveSurfaces(env).size(),
                "default derivation must not invent surfaces for non-box shapes");
    }

    @Test void explicitProviderStillSupportsSlopeSurface() {
        SupportSurface slope = new SupportSurface() {
            @Override public AABB bounds() { return AABB.of(-2, 0, -2, 2, 0.5, 2); }
            @Override public Vector3 normalAt(Vector3 p, NumericTolerance tol) {
                return new Vector3(0, Math.cos(Math.toRadians(30)), Math.sin(Math.toRadians(30)));
            }
            @Override public double heightAt(double x, double z) { return 0.5; }
            @Override public Contact contact(double minX, double maxX, double minZ, double maxZ,
                                             double footY, double probe, NumericTolerance tol) {
                double area = Math.max(0, Math.min(maxX, 2) - Math.max(minX, -2))
                        * Math.max(0, Math.min(maxZ, 2) - Math.max(minZ, -2));
                if (area <= 0) return Contact.none(footY - 0.5);
                double gap = footY - 0.5;
                if (Math.abs(gap) > probe + 1e-9) return Contact.none(gap);
                return new Contact(true, area, normalAt(null, tol), gap);
            }
        };
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(obj(1, new BoxShape(AABB.of(-2, 0, -2, 2, 0.5, 2)))), WORLD);
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING,
                s -> List.of(slope), 1e-9);
        assertTrue(sm.isSupported(profile(), new Vector3(0, 0.5, 0)),
                "explicit SurfaceProvider must still work for slope surfaces");
    }

    @Test void differentialAgainstReferenceOnDeterministicShapes() {
        List<CollisionObject> objs = new ArrayList<>();
        long id = 1;
        objs.add(obj(id++, new BoxShape(AABB.of(0, 0, 0, 1, 1, 1))));            // full block
        objs.add(obj(id++, new BoxShape(AABB.of(3, 0, 0, 4, 0.5, 1))));          // bottom slab
        objs.add(obj(id++, new BoxShape(AABB.of(6, 0.5, 0, 7, 1, 1))));          // top slab
        objs.add(obj(id++, new CompoundShape(List.of(                        // stair-like compound
                new BoxShape(AABB.of(9, 0, 0, 10, 0.5, 1)),
                new BoxShape(AABB.of(9, 0, 0, 10, 1.0, 0.5))))));
        objs.add(obj(id++, new CompoundShape(List.of(                        // fence-like
                new BoxShape(AABB.of(12.375, 0, 0.375, 12.625, 1.5, 0.625)),
                new BoxShape(AABB.of(12.25, 1.0, 0.25, 12.75, 1.25, 0.75))))));
        objs.add(obj(id++, new CompoundShape(List.of(                        // wall-like
                new BoxShape(AABB.of(15.25, 0, 0.25, 15.75, 1.5, 0.75)),
                new BoxShape(AABB.of(15.0, 0, 0.0, 16.0, 1.0, 1.0))))));
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, objs, WORLD);
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
        MovementProfile p = profile();
        double[] heights = {0.0, 0.25, 0.5, 1.0, 1.25, 1.5, 2.0};
        for (int bx = 0; bx < 17; bx++) {
            for (double h : heights) {
                Vector3 pos = new Vector3(bx + 0.5, h, 0.5);
                assertEquals(sm.isSupportedReference(p, pos), sm.isSupported(p, pos),
                        "index vs reference mismatch at " + pos);
            }
        }
    }

    @Test void randomizedDifferentialZeroMismatch() {
        Random rnd = new Random(20261223L);
        int mismatch = 0, trueCount = 0, falseCount = 0;
        for (int trial = 0; trial < 200; trial++) {
            List<CollisionObject> objs = new ArrayList<>();
            int n = 2 + rnd.nextInt(8);
            for (int i = 0; i < n; i++) {
                double x = rnd.nextInt(12) - 6, y = rnd.nextInt(4) - 2, z = rnd.nextInt(12) - 6;
                double w = 0.2 + rnd.nextDouble() * 1.5, h = 0.2 + rnd.nextDouble() * 1.5;
                if (rnd.nextBoolean()) {
                    objs.add(obj(i + 1, new BoxShape(AABB.of(x, y, z, x + w, y + h, z + w))));
                } else {
                    objs.add(obj(i + 1, new CompoundShape(List.of(
                            new BoxShape(AABB.of(x, y, z, x + w, y + h / 2, z + w)),
                            new BoxShape(AABB.of(x, y + h / 2, z, x + w / 2, y + h, z + w))))));
                }
            }
            EnvironmentSnapshot env = new EnvironmentSnapshot(trial + 1, objs, WORLD);
            SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
            MovementProfile p = profile();
            for (int q = 0; q < 20; q++) {
                Vector3 pos = new Vector3(rnd.nextDouble() * 14 - 7, rnd.nextDouble() * 5 - 2, rnd.nextDouble() * 14 - 7);
                boolean a = sm.isSupportedReference(p, pos);
                boolean b = sm.isSupported(p, pos);
                if (a != b) mismatch++;
                if (a) trueCount++; else falseCount++;
            }
        }
        assertEquals(0, mismatch, "optimized support query must match full-scan reference");
        assertTrue(trueCount > 0 && falseCount > 0, "random cases should cover both outcomes");
    }
}
