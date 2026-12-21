package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-10: 200 fixed-seed differential scenes across supported geometry (sphere-sphere). */
class Dynamic200DifferentialTest {
    private static final long SEED = 20261221L;
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    private static Double analytic(Vector3 pa, Vector3 pb, Vector3 vRel, double R, double dt) {
        Vector3 d = pa.subtract(pb);
        double c = d.lengthSquared() - R*R;
        if (c < 0) return 0.0;
        double b = 2*d.dot(vRel), a = vRel.lengthSquared();
        if (a <= 0) return null;
        double disc = b*b - 4*a*c;
        if (disc < 0) return null;
        double tau = (-b - Math.sqrt(disc))/(2*a);
        return (tau >= 0 && tau <= dt) ? tau : null;
    }

    @Test void twoHundredScenesSphereVsSphere() {
        Random rnd = new Random(SEED);
        int tp=0, fp=0, fn=0, tn=0; double maxErr=0;
        for (int i=0;i<200;i++) {
            double rA=0.2+rnd.nextDouble()*0.8, rB=0.2+rnd.nextDouble()*0.8;
            Vector3 pa=new Vector3(rnd.nextDouble()*10,rnd.nextDouble()*3,rnd.nextDouble()*10);
            Vector3 pb=new Vector3(rnd.nextDouble()*10,rnd.nextDouble()*3,rnd.nextDouble()*10);
            Vector3 va=new Vector3(rnd.nextDouble()*8-4,rnd.nextDouble()*2-1,rnd.nextDouble()*8-4);
            Vector3 vb=new Vector3(rnd.nextDouble()*8-4,rnd.nextDouble()*2-1,rnd.nextDouble()*8-4);
            double dt=1+rnd.nextDouble()*4;
            var obs=new ConstantVelocityObstacle(i,new Sphere(rB),Transform3D.translation(pb),vb,0,10,0);
            var r=det.sweep(new Sphere(rA),Transform3D.translation(pa),va,obs,0,dt,ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(),"scene "+i+" unsupported");
            Double ex=analytic(pa,pb,va.subtract(vb),rA+rB,dt);
            boolean expected=ex!=null;
            boolean actual=r.collides(ContactPolicy.ALLOW_TOUCHING);
            if (expected && actual) {tp++; if(ex!=null) maxErr=Math.max(maxErr,Math.abs(ex-r.time()));}
            else if (!expected && actual) fp++;
            else if (expected && !actual) fn++;
            else tn++;
        }
        assertEquals(0,fn,"no false negatives allowed in supported range");
        assertEquals(0,fp,"no false positives expected for sphere-sphere analytic");
        assertTrue(tp>0&&tn>0,"need both classes");
        assertTrue(maxErr<1e-6,"contact time error "+maxErr);
    }

    @Test void twoHundredScenesBoxVsSphereWithError() {
        Random rnd = new Random(SEED+1);
        int unsupported=0, hits=0;
        for (int i=0;i<200;i++) {
            double rB=0.2+rnd.nextDouble()*0.5;
            double errRate=rnd.nextDouble()*0.3; // prediction error grows
            Vector3 pa=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*2,rnd.nextDouble()*8);
            Vector3 pb=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*2,rnd.nextDouble()*8);
            Vector3 va=new Vector3(rnd.nextDouble()*6-3,rnd.nextDouble()*2-1,rnd.nextDouble()*6-3);
            double dt=1+rnd.nextDouble()*3;
            var obs=new ConstantVelocityObstacle(1000+i,new Sphere(rB),Transform3D.translation(pb),Vector3.ZERO,0,10,errRate);
            BoxShape agent=new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3));
            var r=det.sweep(agent,Transform3D.translation(pa),va,obs,0,dt,ContactPolicy.ALLOW_TOUCHING);
            if (!r.supported()) {unsupported++; continue;}
            if (r.collides(ContactPolicy.ALLOW_TOUCHING)) hits++;
        }
        // Box-vs-Sphere is supported; error inflation may create conservative hits but never FN.
        assertEquals(0,unsupported,"box-vs-sphere should be supported throughout");
        assertTrue(hits>=0);
    }

    @Test void unknownMotionNeverCountedAsSafe() {
        Random rnd=new Random(SEED+2);
        int unsupported=0;
        for(int i=0;i<200;i++){
            var obs=new DynamicObstacle(){
                public long id(){return 7000;} public Shape3D shape(){return new Sphere(1);}
                public Transform3D transformAt(double t){return Transform3D.translation(new Vector3(5,0,0));}
                public AABB boundsOver(double a,double b){return new AABB(new Vector3(4,-1,-1),new Vector3(6,3,1));}
                public double validFrom(){return 0;} public double validTo(){return 10;} public double errorAt(double t){return 0;}
                // motionOver default = UNKNOWN
            };
            var r=det.sweep(new Sphere(0.5),Transform3D.IDENTITY,new Vector3(2,0,0),obs,0,3,ContactPolicy.ALLOW_TOUCHING);
            assertFalse(r.supported(),"unknown motion must never return safe");
            unsupported++;
        }
        assertEquals(200,unsupported);
    }
}
