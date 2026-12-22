package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Independent Box-Sphere reference. Uses the analytic point-to-AABB distance function evaluated
 * along relative motion, with interval isolation + bisection (not fixed sampling alone), and
 * two-way TP/TN/FP/FN statistics. This is independent of the CCD's sweepSphereBox implementation.
 */
class Phase12BoxSphereReferenceTest {
    private static final long SEED = 20261222L;
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    /** Analytic distance from point p to axis-aligned box; negative if inside. */
    private static double pointBoxDistance(Vector3 p, AABB b) {
        double dx = Math.max(b.minX()-p.x(), Math.max(0, p.x()-b.maxX()));
        double dy = Math.max(b.minY()-p.y(), Math.max(0, p.y()-b.maxY()));
        double dz = Math.max(b.minZ()-p.z(), Math.max(0, p.z()-b.maxZ()));
        return Math.sqrt(dx*dx+dy*dy+dz*dz);
    }

    /** Box agent (as local AABB) vs moving sphere obstacle, first contact via interval isolation. */
    private static Double reference(Vector3 boxRef, AABB boxLocal, Vector3 vBox,
                                    Vector3 sphereCenter, Vector3 vSphere, double r, double T) {
        // relative: sphere moves with vRel = vSphere - vBox against static box at boxRef+boxLocal
        Vector3 vRel = vSphere.subtract(vBox);
        Vector3 rel0 = sphereCenter.subtract(boxRef);
        AABB stat = new AABB(
                new Vector3(boxLocal.minX(),boxLocal.minY(),boxLocal.minZ()),
                new Vector3(boxLocal.maxX(),boxLocal.maxY(),boxLocal.maxZ()));
        // g(t)=pointBoxDistance(rel0+vRel*t, stat) - r ; find first t in [0,T] with g<=0
        double N = 512;
        double prevT = 0, prev = pointBoxDistance(rel0, stat) - r;
        if (prev <= 0) return 0.0;
        for (int i=1;i<=N;i++){
            double t = T*i/N;
            Vector3 p = rel0.add(vRel.scale(t));
            double cur = pointBoxDistance(p, stat) - r;
            if (cur <= 0) {
                double lo=prevT, hi=t;
                for(int k=0;k<50;k++){double m=(lo+hi)/2; Vector3 pm=rel0.add(vRel.scale(m));
                    if(pointBoxDistance(pm,stat)-r>0)lo=m; else hi=m;}
                return (lo+hi)/2;
            }
            prev=cur; prevT=t;
        }
        return null;
    }

    @Test void twoHundredBoxSphereTwoWayDifferential() {
        Random rnd = new Random(SEED);
        int tp=0,tn=0,fp=0,fn=0; double maxErr=0;
        AABB boxLocal = AABB.of(-0.3,0,-0.3,0.3,1.8,0.3);
        for (int i=0;i<200;i++) {
            Vector3 boxRef = new Vector3(rnd.nextDouble()*8, 0, rnd.nextDouble()*8);
            Vector3 vBox = new Vector3(rnd.nextDouble()*4-2, 0, rnd.nextDouble()*4-2);
            Vector3 sph = new Vector3(rnd.nextDouble()*8, rnd.nextDouble()*2, rnd.nextDouble()*8);
            Vector3 vSph = new Vector3(rnd.nextDouble()*4-2, 0, rnd.nextDouble()*4-2);
            double r = 0.3+rnd.nextDouble()*0.5;
            double T = 0.5+rnd.nextDouble()*2;
            var obs = new ConstantVelocityObstacle(i, new Sphere(r), Transform3D.translation(sph), vSph, 0, 10, 0);
            BoxShape agent = new BoxShape(boxLocal);
            var res = det.sweep(agent, Transform3D.translation(boxRef), vBox, obs, 0, T, ContactPolicy.ALLOW_TOUCHING);
            assertTrue(res.supported(), "scene "+i);
            Double ref = reference(boxRef, boxLocal, vBox, sph, vSph, r, T);
            boolean exp = ref!=null, act = res.collides(ContactPolicy.ALLOW_TOUCHING);
            if (exp&&act){tp++; if(ref!=null)maxErr=Math.max(maxErr,Math.abs(ref-res.time()));}
            else if(!exp&&act)fp++;
            else if(exp&&!act){fn++; System.out.println("FN "+i);}
            else tn++;
        }
        assertEquals(0, fn, "box-sphere false negative");
        // Conservative bounding sphere may false-positive; record, do not assert zero.
        System.out.println("BoxSphere differential TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" maxErr="+maxErr);
        assertTrue(tp>0 && tn>0, "need both hit and miss scenes");
        assertTrue(maxErr < 1.0, "conservative contact time error "+maxErr);
    }
}
