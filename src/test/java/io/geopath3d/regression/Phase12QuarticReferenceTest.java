package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.dynamic.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Phase-12: independent reference for accelerating sphere-sphere CCD via interval root isolation.
 * f(t)=|r0+v t+0.5 a t^2|^2 - R^2 is quartic; f'(t)=2 r(t)·(v+a t) is cubic. We isolate roots by
 * bisecting on intervals bounded by cubic critical points (found by grid + bisection), which is
 * independent of the CCD under test. Two-way TP/TN/FP/FN statistics.
 */
class Phase12QuarticReferenceTest {
    private static final long SEED = 20261222L;
    private final DynamicCollisionDetector det = new DynamicCollisionDetector();

    private static double f(Vector3 r0, Vector3 v, Vector3 a, double R, double t) {
        Vector3 r = r0.add(v.scale(t)).add(a.scale(0.5*t*t));
        return r.lengthSquared() - R*R;
    }
    private static double df(Vector3 r0, Vector3 v, Vector3 a, double t) {
        Vector3 r = r0.add(v.scale(t)).add(a.scale(0.5*t*t));
        Vector3 vel = v.add(a.scale(t));
        return 2 * r.dot(vel);
    }

    /** Independent reference: first t in [0,T] with f(t)<=0, via critical-point isolation. */
    private static Double referenceFirstContact(Vector3 r0, Vector3 v, Vector3 a, double R, double T) {
        if (f(r0,v,a,R,0) <= 0) return 0.0;
        // find critical points of f on [0,T] via grid sign changes of f' + bisection
        List<Double> crit = new ArrayList<>();
        crit.add(0.0); crit.add(T);
        int G = 256;
        double prev = df(r0,v,a,0), prevT = 0;
        for (int i=1;i<=G;i++){
            double t = T*i/G, cur = df(r0,v,a,t);
            if (cur==0 || (cur<0)!=(prev<0)) {
                double lo=prevT, hi=t;
                for(int k=0;k<60;k++){double m=(lo+hi)/2; if((df(r0,v,a,m)<0)==(prev<0))lo=m; else hi=m;}
                crit.add((lo+hi)/2);
            }
            prev=cur; prevT=t;
        }
        crit.sort(Double::compareTo);
        // on each monotonic interval, if f changes sign (or min<=0) bisect for first root
        for (int i=0;i+1<crit.size();i++){
            double lo=crit.get(i), hi=crit.get(i+1);
            double flo=f(r0,v,a,R,lo), fhi=f(r0,v,a,R,hi);
            if (flo<=0) return lo;
            if (fhi<=0 || flo*fhi<0){
                for(int k=0;k<60;k++){double m=(lo+hi)/2; if(f(r0,v,a,R,m)>0)lo=m; else hi=m;}
                return (lo+hi)/2;
            }
        }
        return null;
    }

    @Test void twoHundredAcceleratingTwoWayDifferential() {
        Random rnd = new Random(SEED);
        int tp=0,tn=0,fp=0,fn=0; double maxErr=0;
        for (int i=0;i<200;i++) {
            Vector3 pa = new Vector3(rnd.nextDouble()*6-3, rnd.nextDouble()*4-2, rnd.nextDouble()*6-3);
            Vector3 pb = new Vector3(rnd.nextDouble()*6-3, rnd.nextDouble()*4-2, rnd.nextDouble()*6-3);
            Vector3 vA = new Vector3(rnd.nextDouble()*4-2, rnd.nextDouble()*2-1, rnd.nextDouble()*4-2);
            Vector3 aA = new Vector3(rnd.nextDouble()*4-2, rnd.nextDouble()*2-1, rnd.nextDouble()*4-2);
            Vector3 vB = new Vector3(rnd.nextDouble()*2-1, 0, rnd.nextDouble()*2-1);
            double T = 0.5+rnd.nextDouble()*2;
            double R = 1.0; // two spheres r=0.5 each
            var obs = new ConstantVelocityObstacle(i, new Sphere(0.5), Transform3D.translation(pb), vB, 0, 10, 0);
            var r = det.sweepAccelerating(new Sphere(0.5), Transform3D.translation(pa), vA, aA, obs, 0, T, 64,
                    ContactPolicy.ALLOW_TOUCHING);
            assertTrue(r.supported(), "scene "+i);
            Vector3 r0 = pa.subtract(pb), vRel = vA.subtract(vB);
            Double ref = referenceFirstContact(r0, vRel, aA, R, T);
            boolean expHit = ref != null, actHit = r.collides(ContactPolicy.ALLOW_TOUCHING);
            if (expHit && actHit) { tp++; maxErr = Math.max(maxErr, Math.abs(ref - r.time())); }
            else if (!expHit && actHit) fp++;
            else if (expHit && !actHit) fn++;
            else tn++;
        }
        assertEquals(0, fn, "accelerating CCD false negative count");
        // conservative inflation may create false positives; record them, don't assert zero
        assertTrue(tp > 0 && tn > 0, "scenes need both hits and misses");
        assertTrue(maxErr < 0.05, "contact-time error " + maxErr);
    }
}
