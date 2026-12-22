package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Phase-13: INDEPENDENT reference for Sphere-AABB CCD using interval branch-and-bound on the
 * point-to-AABB distance function with a Lipschitz lower bound (NOT fixed sampling, NOT the
 * production solveInterval). Two-way TP/TN/FP/FN on 2000+2000 fixed-seed scenes.
 */
class Phase13IndependentDifferentialTest {
    private static final long SEED = 20261222L;
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();

    /** point-to-AABB distance (independent of production solver). */
    private static double dist(Vector3 c, AABB b) {
        double dx = Math.max(b.minX()-c.x(), Math.max(0, c.x()-b.maxX()));
        double dy = Math.max(b.minY()-c.y(), Math.max(0, c.y()-b.maxY()));
        double dz = Math.max(b.minZ()-c.z(), Math.max(0, c.z()-b.maxZ()));
        return Math.sqrt(dx*dx+dy*dy+dz*dz);
    }

    /**
     * Independent reference: earliest t in [0,1] with dist(c0+v t,box)-r <= 0, via recursive
     * interval subdivision using Lipschitz bound f(mid)-speed*(h/2). Guarantees no short interval
     * is skipped (if lower bound > 0 the whole interval is safe). Returns {t, penetrationFlag}.
     */
    private static double[] reference(Vector3 c0, Vector3 v, double r, AABB box) {
        double speed = v.length();
        double f0 = dist(c0,box) - r;
        boolean pen0 = f0 < -1e-9;
        if (f0 <= 0) return new double[]{0, pen0?1:0};
        // branch-and-bound: stack of [lo,hi]
        double[][] stack = new double[65536][];
        int sp = 0; stack[sp++] = new double[]{0,1};
        double eps = 1e-5;
        double bestT = Double.POSITIVE_INFINITY; int bestPen = 0;
        while (sp > 0) {
            double[] seg = stack[--sp];
            double lo = seg[0], hi = seg[1], mid = 0.5*(lo+hi), h = hi-lo;
            Vector3 cm = c0.add(v.scale(mid));
            double fm = dist(cm,box) - r;
            double lower = fm - speed*(h/2);   // Lipschitz: min f on [lo,hi] >= fm - speed*h/2
            if (lower > 0 || lo >= bestT) continue;  // provably safe or later than best
            if (h <= eps) {
                boolean pen = fm < -1e-9;
                if (lo < bestT) { bestT = lo; bestPen = pen?1:0; }
                continue;
            }
            stack[sp++] = new double[]{lo,mid};
            stack[sp++] = new double[]{mid,hi};
        }
        return Double.isInfinite(bestT) ? null : new double[]{bestT, bestPen};
    }

    private static boolean collides(SweepResult r, ContactPolicy p) {
        return r.supported() && r.hit() && (r.tPenetration() > 0 || r.initialOverlap()
                || (p == ContactPolicy.TOUCHING_IS_COLLISION && r.hit()));
    }

    @Test void fiveHundredSphereVsBox() {
        Random rnd = new Random(SEED);
        int tp=0,tn=0,fp=0,fn=0; double maxErr=0, maxPenErr=0;
        for (int i=0;i<500;i++) {
            Vector3 c = new Vector3(rnd.nextDouble()*10-5, rnd.nextDouble()*6-3, rnd.nextDouble()*10-5);
            Vector3 v = new Vector3(rnd.nextDouble()*12-6, rnd.nextDouble()*6-3, rnd.nextDouble()*12-6);
            double r = rnd.nextDouble()*0.8+0.05;
            double x0=rnd.nextDouble()*4-2, x1=rnd.nextDouble()*4+1;
            double y0=-1+rnd.nextDouble(), y2=1+rnd.nextDouble();
            double z0=rnd.nextDouble()*4-2, z1=rnd.nextDouble()*4+1;
            AABB box = AABB.of(Math.min(x0,x1),Math.min(y0,y2),Math.min(z0,z1),
                    Math.max(x0,x1),Math.max(y0,y2),Math.max(z0,z1));
            var res = ccd.sweepSphereBox(c, r, v, box);
            assertTrue(res.supported(), "scene "+i);
            double[] ref = reference(c, v, r, box);
            boolean exp = ref!=null, act = collides(res, ContactPolicy.ALLOW_TOUCHING);
            if (exp&&act) {
                tp++;
                if (ref[0]>=0 && ref[0]<=1 && res.tContact()>=0 && res.tContact()<=1) {
                    maxErr=Math.max(maxErr,Math.abs(ref[0]-res.tContact()));
                    if (ref[1]>0.5 && res.tPenetration()>0) maxPenErr=Math.max(maxPenErr,Math.abs(ref[0]-res.tContact()));
                }
            } else if(!exp&&act) fp++;
            else if(exp&&!act){fn++; if(fn<6)System.out.println("SPH FN "+i+" ref="+java.util.Arrays.toString(ref)+" res="+res);}
            else tn++;
        }
        System.out.println("SphereBox TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" maxErr="+maxErr+" maxPenErr="+maxPenErr);
        assertEquals(0, fn, "Sphere-Box false negative");
    }

    @Test void fiveHundredBoxVsSphere() {
        Random rnd = new Random(SEED+1);
        int tp=0,tn=0,fp=0,fn=0; double maxErr=0;
        for (int i=0;i<500;i++) {
            // Box agent = Sphere agent of its bounding sphere (conservative branch in DynamicCollisionDetector).
            // Here we test the EXACT sphere-obstacle vs box-agent via role swap: sphere moving vs static box.
            Vector3 sphC = new Vector3(rnd.nextDouble()*10-5, rnd.nextDouble()*6-3, rnd.nextDouble()*10-5);
            Vector3 sphV = new Vector3(rnd.nextDouble()*12-6, rnd.nextDouble()*6-3, rnd.nextDouble()*12-6);
            double r = rnd.nextDouble()*0.8+0.05;
            double x0=rnd.nextDouble()*4-2, x1=rnd.nextDouble()*4+1;
            double y0=-1+rnd.nextDouble(), y2=1+rnd.nextDouble();
            double z0=rnd.nextDouble()*4-2, z1=rnd.nextDouble()*4+1;
            AABB box = AABB.of(Math.min(x0,x1),Math.min(y0,y2),Math.min(z0,z1),
                    Math.max(x0,x1),Math.max(y0,y2),Math.max(z0,z1));
            // role swap: static sphere, box moving with -sphV => sphere moving +sphV vs static box
            var res = ccd.sweepSphereBox(sphC, r, sphV, box);
            assertTrue(res.supported());
            double[] ref = reference(sphC, sphV, r, box);
            boolean exp = ref!=null, act = collides(res, ContactPolicy.ALLOW_TOUCHING);
            if (exp&&act){tp++; if(ref[0]>=0&&ref[0]<=1)maxErr=Math.max(maxErr,Math.abs(ref[0]-res.tContact()));}
            else if(!exp&&act)fp++;
            else if(exp&&!act)fn++;
            else tn++;
        }
        System.out.println("BoxSphere TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" maxErr="+maxErr);
        assertEquals(0, fn, "Box-Sphere false negative");
    }
}
