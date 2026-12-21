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

import static org.junit.jupiter.api.Assertions.*;

/** Phase-5: general support surface tests (slopes, polygons, contact area, multi-surface). */
class SupportSurfaceTest {
    private static final AABB W = AABB.of(-20, -5, -20, 20, 20, 20);
    private static MovementProfile prof(double slopeDeg, double halfWidth) {
        return MovementProfile.builder("a", new BoxShape(AABB.of(-halfWidth, 0, -halfWidth, halfWidth, 1.8, halfWidth)))
                .maxHorizontalStep(1).maxUpStep(1).maxDownStep(1)
                .requiresGroundSupport(true).maxSlopeRadians(Math.toRadians(slopeDeg)).build();
    }
    private static SupportModel model(SurfaceProvider sp, double minArea) {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), W);
        return new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING, sp, minArea);
    }
    private static SupportSurface slope(double deg) {
        // plane y = tan(deg)*z, normal ∝ (0,1,-tan); inside z∈[-2,2]
        double t = Math.tan(Math.toRadians(deg));
        Vector3 n = new Vector3(0, 1, -t).normalize(NumericTolerance.DEFAULT);
        List<Vector3> v = List.of(
                new Vector3(-3, -3 * t, -3),
                new Vector3(3, -3 * t, -3),
                new Vector3(3, 3 * t, 3),
                new Vector3(-3, 3 * t, 3));
        return new PlanarSupportSurface(new ConvexPolygon(v));
    }

    @Test void boxTopStillWorks() {
        SupportModel m = model(s -> List.of(new BoxTopSurface(AABB.of(-2, -1, -2, 2, 0, 2))), 1e-9);
        assertTrue(m.isSupported(prof(80, 0.3), new Vector3(0, 0, 0)));
        assertFalse(m.isSupported(prof(80, 0.3), new Vector3(0, 0.5, 0)));
    }

    @Test void slopeSupportsWithTolerance() {
        SupportModel m = model(s -> List.of(slope(15)), 1e-9);
        // point on slope at z=0 -> y=0
        assertTrue(m.isSupported(prof(30, 0.3), new Vector3(0, 0, 0)), "15° slope within 30° limit");
    }

    @Test void slope45BoundaryIsNotRejectedByFloatingPointNoise() {
        // 45° normal has nx and ny equal in theory; floating point may make nx slightly > ny.
        // Must still be treated as a support surface (phase-5 P0 bug).
        SupportModel m = model(s -> List.of(slope(45)), 1e-9);
        assertTrue(m.isSupported(prof(60, 0.3), new Vector3(0, 0, 0)), "45° slope must be supported");
    }

    @Test void slopeEdgeHeightUsesFootCentre() {
        // Phase-5 bug: clipped-vertex average height drifts near a slope edge, causing
        // a foot that is actually on the surface to be judged unsupported.
        SupportModel m = model(s -> List.of(slope(30)), 1e-9);
        double t = Math.tan(Math.toRadians(30));
        // x near edge (polygon spans x∈[-3,3]); z=0 -> surface y=0. Foot centre must be used.
        assertTrue(m.isSupported(prof(60, 0.05), new Vector3(2.96, 0, 0)),
                "foot near slope edge must still be supported");
    }

    @Test void slopeExceedingMaxSlopeIsRejected() {
        SupportModel m = model(s -> List.of(slope(30)), 1e-9);
        assertFalse(m.isSupported(prof(10, 0.3), new Vector3(0, 0, 0)), "30° slope exceeds 10° limit");
    }

    @Test void contactAreaThresholdRejectsTinyOverlap() {
        SupportSurface box = new BoxTopSurface(AABB.of(-2, -1, -2, 2, 0, 2));
        // agent at x=2.05 with halfWidth 0.1 -> footprint [1.95,2.15], overlap 0.05 in x
        SupportModel tiny = model(s -> List.of(box), 1e-9);
        assertTrue(tiny.isSupported(prof(80, 0.1), new Vector3(2.05, 0, 0)));
        SupportModel strict = model(s -> List.of(box), 1.0);
        assertFalse(strict.isSupported(prof(80, 0.1), new Vector3(2.05, 0, 0)), "tiny overlap below area threshold");
    }

    @Test void multipleSurfacesCombine() {
        SupportModel m = model(s -> List.of(
                new BoxTopSurface(AABB.of(-2, -1, -2, -0.5, 0, 2)),
                new BoxTopSurface(AABB.of(0.5, -1, -2, 2, 0, 2))), 1e-9);
        // agent width 2 spans both, center gap has no single surface covering it
        assertTrue(m.isSupported(prof(80, 1), new Vector3(0, 0, 0)), "two surfaces jointly support wide agent");
    }

    @Test void wallIsRejectedAsSupport() {
        // steep polygon (near vertical) must not be a support surface
        List<Vector3> v = List.of(new Vector3(0, -2, 0), new Vector3(0.01, -2, 0), new Vector3(0.01, 2, 0), new Vector3(0, 2, 0));
        SupportModel m = model(s -> List.of(new PlanarSupportSurface(new ConvexPolygon(v))), 1e-9);
        assertFalse(m.isSupported(prof(80, 0.3), new Vector3(0, 0, 0)));
    }
}
