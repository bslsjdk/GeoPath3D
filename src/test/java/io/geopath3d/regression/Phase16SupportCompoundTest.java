package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.*;
import io.geopath3d.support.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-16: SupportModel must expand CompoundShape children (no invented top surface). */
class Phase16SupportCompoundTest {
    private static final AABB WORLD = AABB.of(-5,-5,-5, 5,5,5);
    private static MovementProfile profile() {
        return MovementProfile.builder("p", new BoxShape(AABB.of(-0.1,0,-0.1,0.1,1.8,0.1)))
                .maxHorizontalStep(1).maxUpStep(1).maxDownStep(1).requiresGroundSupport(true).groundSupportProbe(0.05).build();
    }

    /** Stair-like compound: lower half (y 0..0.5) + upper step (y 0..1.0) on one side. */
    private static EnvironmentSnapshot stairSnapshot() {
        // lower slab across the whole block at y=0..0.5, upper step at x=0..1,y=0..1
        CompoundShape stair = new CompoundShape(List.of(
                new BoxShape(AABB.of(0,0,0, 1,0.5,1)),
                new BoxShape(AABB.of(0,0,0, 1,1.0,0.5)))); // upper step at z 0..0.5
        CollisionObject obj = new CollisionObject(1, stair, Transform3D.IDENTITY);
        return new EnvironmentSnapshot(1, List.of(obj), WORLD);
    }

    @Test void standingOnLowerHalfSupported() {
        SupportModel sm = new SupportModel(new CollisionWorld(stairSnapshot()), ContactPolicy.ALLOW_TOUCHING);
        // player feet on top of lower half at y=0.5 (z=0.9 area, well away from upper step z<=0.5)
        assertTrue(sm.isSupported(profile(), new Vector3(0.5, 0.5, 0.9)),
                "feet on the real lower-half top surface must be supported");
    }

    @Test void standingOnUpperStepSupported() {
        SupportModel sm = new SupportModel(new CollisionWorld(stairSnapshot()), ContactPolicy.ALLOW_TOUCHING);
        assertTrue(sm.isSupported(profile(), new Vector3(0.5, 1.0, 0.25)),
                "feet on the real upper step top surface must be supported");
    }

    @Test void noSupportInInventedAirAboveLowerHalf() {
        SupportModel sm = new SupportModel(new CollisionWorld(stairSnapshot()), ContactPolicy.ALLOW_TOUCHING);
        // y=1.0 above the lower half (z=0.9) is empty air: the union AABB (top y=1.0) would
        // have wrongly reported support here. Per-child expansion must NOT support it.
        assertFalse(sm.isSupported(profile(), new Vector3(0.5, 1.0, 0.9)),
                "air above lower half must not be an invented support surface");
    }

    @Test void fenceRailsNotMergedIntoTop() {
        // isolated fence: post 0..1.5 + rails 1.0..1.25; union top 1.5, rail top 1.25
        CompoundShape fence = new CompoundShape(List.of(
                new BoxShape(AABB.of(0.375,0,0.375, 0.625,1.5,0.625)),
                new BoxShape(AABB.of(0.25,1.0,0.25, 0.75,1.25,0.75))));
        CollisionObject obj = new CollisionObject(1, fence, Transform3D.IDENTITY);
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(obj), WORLD);
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
        // standing on the rail top (1.25) away from the post (post x 0.375..0.625)
        assertTrue(sm.isSupported(profile(), new Vector3(0.3, 1.25, 0.5)),
                "rail top surface must be a real support");
        // standing at 1.5 outside the post footprint (post x 0.375..0.625) must NOT be supported
        assertFalse(sm.isSupported(profile(), new Vector3(0.2, 1.5, 0.5)),
                "post top must not be merged across the whole union AABB");
    }

    @Test void boxStillWorksAsBefore() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1,
                List.of(new CollisionObject(1, new BoxShape(AABB.of(0,0,0, 1,1,1)), Transform3D.IDENTITY)), WORLD);
        SupportModel sm = new SupportModel(new CollisionWorld(env), ContactPolicy.ALLOW_TOUCHING);
        assertTrue(sm.isSupported(profile(), new Vector3(0.5, 1.0, 0.5)));
        assertFalse(sm.isSupported(profile(), new Vector3(0.5, 1.5, 0.5)));
    }
}
