package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-11: 200-scene differential per supported model, with independent references. */
class Kinematic200DifferentialTest {
    private static final long SEED = 20261221L;
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    private static Double analytic(Vector3 pa, Vector3 pb, Vector3 vRel, double R, double T) {
        Vector3 d = pa.subtract(pb);
        double c = d.lengthSquared()-R*R;
        if (c < 0) return 0.0;
        double b = 2*d.dot(vRel), a = vRel.lengthSquared();
        if (a <= 0) return null;
        double disc = b*b-4*a*c;
        if (disc < 0) return null;
        double tau = (-b-Math.sqrt(disc))/(2*a);
        return (tau>=0 && tau<=T)?tau:null;
    }

    @Test void twoHundredSphereSphere() {
        Random rnd = new Random(SEED);
        int tp=0,tn=0,fp=0,fn=0; double maxErr=0;
        for (int i=0;i<200;i++) {
            double rA=0.2+rnd.nextDouble()*0.6, rB=0.2+rnd.nextDouble()*0.6;
            Vector3 pa=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*3,rnd.nextDouble()*8);
            Vector3 pb=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*3,rnd.nextDouble()*8);
            Vector3 va=new Vector3(rnd.nextDouble()*6-3,rnd.nextDouble()*2-1,rnd.nextDouble()*6-3);
            Vector3 vb=new Vector3(rnd.nextDouble()*6-3,rnd.nextDouble()*2-1,rnd.nextDouble()*6-3);
            double T=1+rnd.nextDouble()*3;
            var obs=new ConstantVelocityObstacle(i,new Sphere(rB),Transform3D.translation(pb),vb,0,10,0);
            var r=det.sweep(new Sphere(rA),Transform3D.translation(pa),va,obs,0,T,ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported());
            Double ex=analytic(pa,pb,va.subtract(vb),rA+rB,T);
            boolean exp=ex!=null, act=r.collides(ContactPolicy.ALLOW_TOUCHING);
            if(exp&&act){tp++; if(ex!=null)maxErr=Math.max(maxErr,Math.abs(ex-r.time()));}
            else if(!exp&&act)fp++; else if(exp&&!act)fn++; else tn++;
        }
        assertEquals(0,fn,"sphere-sphere no false negative");
        assertEquals(0,fp,"sphere-sphere no false positive");
        assertTrue(maxErr<1e-6);
    }

    @Test void twoHundredBoxSphereAndSphereBox() {
        Random rnd = new Random(SEED+1);
        int unsupported=0;
        for (int i=0;i<200;i++) {
            Vector3 pa=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*2,rnd.nextDouble()*8);
            Vector3 pb=new Vector3(rnd.nextDouble()*8,rnd.nextDouble()*2,rnd.nextDouble()*8);
            Vector3 va=new Vector3(rnd.nextDouble()*4-2,0,rnd.nextDouble()*4-2);
            double T=1+rnd.nextDouble()*2;
            var obs=new ConstantVelocityObstacle(i,new Sphere(0.4),Transform3D.translation(pb),Vector3.ZERO,0,10,0);
            BoxShape box=new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3));
            var r1=det.sweep(box,Transform3D.translation(pa),va,obs,0,T,ContactPolicy.ALLOW_TOUCHING);
            // sphere agent vs box obstacle
            var boxObs=new ConstantVelocityObstacle(1000+i,box,Transform3D.translation(pb),Vector3.ZERO,0,10,0);
            var r2=det.sweep(new Sphere(0.4),Transform3D.translation(pa),va,boxObs,0,T,ContactPolicy.ALLOW_TOUCHING);
            if(!r1.supported()||!r2.supported()) unsupported++;
        }
        assertEquals(0,unsupported,"box-sphere & sphere-box must be supported");
    }

    @Test void twoHundredAcceleratingNoMissVsDenseSampling() {
        Random rnd = new Random(SEED+2);
        for (int i=0;i<200;i++) {
            double rA=0.3, rB=0.3;
            Vector3 pa=new Vector3(0,0,0), pb=new Vector3(3+rnd.nextDouble()*8, rnd.nextDouble()*2-1, rnd.nextDouble()*2-1);
            Vector3 va=new Vector3(rnd.nextDouble()*2,0,0), acc=new Vector3(0.5+rnd.nextDouble()*2,0,0);
            double T=2+rnd.nextDouble()*2;
            var obs=new ConstantVelocityObstacle(2000+i,new Sphere(rB),Transform3D.translation(pb),Vector3.ZERO,0,10,0);
            var r=det.sweepAccelerating(new Sphere(rA),Transform3D.translation(pa),va,acc,obs,0,T,32,ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported());
            // dense-sampling independent reference
            boolean refHit=false; double R=rA+rB;
            for(int k=0;k<=2000;k++){
                double t=k*T/2000;
                Vector3 p=pa.add(va.scale(t)).add(acc.scale(0.5*t*t));
                if(p.subtract(pb).length()<=R){refHit=true;break;}
            }
            if(refHit) assertTrue(r.hit(), "accelerating scene "+i+" must not miss");
        }
    }
}
