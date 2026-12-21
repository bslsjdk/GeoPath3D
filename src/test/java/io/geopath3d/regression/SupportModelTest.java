package io.geopath3d.regression;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.movement.*;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-3 support model tests: geometric definition + counterexamples from phase-2 F6. */
class SupportModelTest {
    private static CollisionObject box(long id,double x0,double y0,double z0,double x1,double y1,double z1){
        return new CollisionObject(id,new BoxShape(AABB.of(x0,y0,z0,x1,y1,z1)),Transform3D.IDENTITY);
    }
    private static MovementProfile prof(double hx,double hz){
        return MovementProfile.builder("a",new BoxShape(AABB.of(-hx,0,-hz,hx,1.8,hz)))
                .maxHorizontalStep(1).maxUpStep(1).maxDownStep(1).requiresGroundSupport(true).build();
    }
    private static SupportModel model(List<CollisionObject> obs, AABB bounds){
        EnvironmentSnapshot e=new EnvironmentSnapshot(1,obs,bounds);
        return new SupportModel(new CollisionWorld(e), ContactPolicy.ALLOW_TOUCHING);
    }

    @Test void gapTooFarIsNotSupport() {
        SupportModel m = model(List.of(box(1,4.7,-1,4.7,5.3,-0.9,5.3)), AABB.of(0,-2,0,10,10,10));
        assertFalse(m.isSupported(prof(0.3,0.3), new Vector3(5,0,5)), "0.9 gap exceeds probe");
    }

    @Test void touchingFloorIsSupport() {
        SupportModel m = model(List.of(box(1,4.7,-0.02,4.7,5.3,0,5.3)), AABB.of(0,-2,0,10,10,10));
        assertTrue(m.isSupported(prof(0.3,0.3), new Vector3(5,0,5)));
    }

    @Test void overheadObjectIsNotSupport() {
        // object bottom at y=1, feet at y=0 -> overhead, not support
        SupportModel m = model(List.of(box(1,4.7,1,4.7,5.3,1.05,5.3)), AABB.of(0,-2,0,10,10,10));
        assertFalse(m.isSupported(prof(0.3,0.3), new Vector3(5,0,5)));
    }

    @Test void agentSizeAffectsSupport() {
        // two pillars at x∈[-2,-1] and x∈[1,2]; agent width 4 spans both
        List<CollisionObject> obs = List.of(box(1,-2,-1,-2,-1,0,2), box(2,1,-1,-2,2,0,2));
        SupportModel m = model(obs, AABB.of(-5,-2,-5,5,10,5));
        assertFalse(m.isSupported(prof(0.3,0.3), new Vector3(0,0,0)), "small agent center fits gap -> no support");
        assertTrue(m.isSupported(prof(2,2), new Vector3(0,0,0)), "wide agent spans pillars -> supported");
    }

    @Test void longSegmentWithMiddleGapIsNotContinuouslySupported() {
        // floor only at x∈[0,3] and x∈[7,10]; segment (1,0,5)->(9,0,5) crosses a 4-unit gap
        List<CollisionObject> obs = List.of(box(1,0,-1,0,3,0,10), box(2,7,-1,0,10,0,10));
        SupportModel m = model(obs, AABB.of(0,-2,0,10,10,10));
        assertTrue(m.isSupported(prof(0.3,0.3), new Vector3(1,0,5)));
        assertTrue(m.isSupported(prof(0.3,0.3), new Vector3(9,0,5)));
        assertFalse(m.isSupported(prof(0.3,0.3), new Vector3(5,0,5)));
        double f = m.unsupportedFraction(prof(0.3,0.3), new Vector3(1,0,5), new Vector3(9,0,5));
        assertTrue(f > 0, "middle gap must make segment unsupported, got fraction=" + f);
        assertFalse(m.supportAlong(prof(0.3,0.3), new Vector3(1,0,5), new Vector3(9,0,5)));
    }

    @Test void flatFloorSegmentFullySupported() {
        SupportModel m = model(List.of(box(1,0,-1,0,10,0,10)), AABB.of(0,-2,0,10,10,10));
        assertTrue(m.supportAlong(prof(0.3,0.3), new Vector3(1,0,1), new Vector3(9,0,9)));
    }

    @Test void noRequirementMeansAlwaysSupported() {
        MovementProfile free = MovementProfile.builder("free",new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)))
                .maxHorizontalStep(1).build();
        SupportModel m = model(List.of(), AABB.of(0,-2,0,10,10,10));
        assertTrue(m.isSupported(free, new Vector3(5,5,5)));
        assertEquals(-1, m.unsupportedFraction(free, new Vector3(0,0,0), new Vector3(1,1,1)));
    }
}
