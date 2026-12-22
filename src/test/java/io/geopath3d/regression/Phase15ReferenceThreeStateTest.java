package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Phase-15: independent reference with EXPLICIT three-state result. A leaf interval that still
 * allows contact is NOT reported as contact - it is REFERENCE_UNCERTAIN unless the contact can
 * actually be proven (there exists a point with f<=0, or a sign change proves a root).
 * 5000-scene differential with mandatory FP/FN/UNSUPPORTED/stack-overflow assertions.
 */
class Phase15ReferenceThreeStateTest {
    private static final long SEED = 20261222L;
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();

    enum RefState { CONTACT_PROVEN, NO_CONTACT_PROVEN, REFERENCE_UNCERTAIN }
    static final class RefResult {
        final RefState state; final double tContact; final boolean penetrating;
        RefResult(RefState s, double t, boolean p){ state=s; tContact=t; penetrating=p; }
    }

    private static double dist(Vector3 c, AABB b) {
        double dx=Math.max(b.minX()-c.x(),Math.max(0,c.x()-b.maxX()));
        double dy=Math.max(b.minY()-c.y(),Math.max(0,c.y()-b.maxY()));
        double dz=Math.max(b.minZ()-c.z(),Math.max(0,c.z()-b.maxZ()));
        return Math.sqrt(dx*dx+dy*dy+dz*dz);
    }

    /**
     * Interval branch-and-bound with three-state leaf classification.
     * NO_CONTACT_PROVEN when f(mid)-speed*h/2 > 0 (whole interval provably separated).
     * CONTACT_PROVEN when a leaf interval has a proven f<=0 point (midpoint or endpoint).
     * REFERENCE_UNCERTAIN when precision/stack limits are hit without proof.
     */
    private static RefResult reference(Vector3 c0, Vector3 v, double r, AABB box,
                                       boolean[] overflow, int maxLeaves) {
        double speed = v.length();
        double f0 = dist(c0, box) - r;
        double scale = Math.max(1.0, Math.max(r, box.size().length()));
        if (f0 <= 0) {
            // initial contact; direction decides penetration vs tangency
            double h = 1e-6;
            double fh = dist(c0.add(v.scale(h)), box) - r;
            boolean pen = fh < f0 - 1e-12*scale || f0 < -1e-12*scale;
            return new RefResult(RefState.CONTACT_PROVEN, 0.0, pen);
        }
        double eps = 1e-9;
        // Reusable flat stacks (avoid per-scene 262k allocations -> keeps suite runtime sane).
        double[] slo = new double[4096], shi = new double[4096];
        int sp = 0; slo[sp] = 0; shi[sp] = 1; sp++;
        int leaves = 0;
        boolean uncertain = false;
        while (sp > 0) {
            sp--;
            double lo = slo[sp], hi = shi[sp], mid = 0.5*(lo+hi), h = hi-lo;
            if (h <= eps) { leaves++; if (leaves > maxLeaves) { uncertain = true; break; } }
            double fm = dist(c0.add(v.scale(mid)), box) - r;
            if (fm - speed*(h/2) > 0) continue;          // provably separated
            if (fm <= 0) return new RefResult(RefState.CONTACT_PROVEN, mid, true);
            double flo = dist(c0.add(v.scale(lo)), box) - r;
            double fhi = dist(c0.add(v.scale(hi)), box) - r;
            if (flo <= 0) return new RefResult(RefState.CONTACT_PROVEN, lo, true);
            if (fhi <= 0) return new RefResult(RefState.CONTACT_PROVEN, hi, true);
            if (h <= eps) { uncertain = true; continue; }
            if (sp + 2 > slo.length) { overflow[0] = true; uncertain = true; break; }
            slo[sp] = lo; shi[sp] = mid; sp++;
            slo[sp] = mid; shi[sp] = hi; sp++;
        }
        if (uncertain) return new RefResult(RefState.REFERENCE_UNCERTAIN, Double.NaN, false);
        return new RefResult(RefState.NO_CONTACT_PROVEN, Double.NaN, false);
    }

    private static AABB randomBox(Random rnd) {
        double x0=rnd.nextDouble()*4-2, x1=rnd.nextDouble()*4+1;
        double y0=-1+rnd.nextDouble(), y2=1+rnd.nextDouble();
        double z0=rnd.nextDouble()*4-2, z1=rnd.nextDouble()*4+1;
        return AABB.of(Math.min(x0,x1),Math.min(y0,y2),Math.min(z0,z1),
                Math.max(x0,x1),Math.max(y0,y2),Math.max(z0,z1));
    }

    @Test void fiveThousandSphereVsBoxDifferential() {
        Random rnd = new Random(SEED);
        int tp=0,tn=0,fp=0,fn=0,uns=0,refUnc=0,refOvf=0;
        for (int i=0;i<5000;i++) {
            Vector3 c=new Vector3(rnd.nextDouble()*10-5,rnd.nextDouble()*6-3,rnd.nextDouble()*10-5);
            Vector3 v=new Vector3(rnd.nextDouble()*12-6,rnd.nextDouble()*6-3,rnd.nextDouble()*12-6);
            double r=rnd.nextDouble()*0.8+0.05;
            AABB box=randomBox(rnd);
            var res=ccd.sweepSphereBox(c,r,v,box);
            if(!res.supported()){uns++; continue;}
            boolean[] ovf=new boolean[1];
            RefResult rr=reference(c,v,r,box,ovf,200000);
            if(ovf[0])refOvf++;
            if(rr.state==RefState.REFERENCE_UNCERTAIN){refUnc++; continue;}
            boolean exp=rr.state==RefState.CONTACT_PROVEN;
            boolean act=res.collides(ContactPolicy.ALLOW_TOUCHING);
            if(exp&&act)tp++; else if(!exp&&act)fp++; else if(exp&&!act)fn++; else tn++;
        }
        System.out.println("SphereBox TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" UNS="+uns+" refUnc="+refUnc+" refOvf="+refOvf);
        assertEquals(0,fn,"FN must be 0");
        assertEquals(0,fp,"FP must be 0");
        assertEquals(0,uns,"benign scenes must not be UNSUPPORTED");
        assertEquals(0,refOvf,"reference stack overflow must be 0");
        assertEquals(0,refUnc,"reference must prove every benign scene (no REFERENCE_UNCERTAIN)");
    }

    @Test void fiveThousandBoxAgentVsSphereRoleSwapRealApi() {
        Random rnd = new Random(SEED+1);
        int tp=0,tn=0,fp=0,fn=0,uns=0,refUnc=0,refOvf=0,swapMismatch=0;
        for (int i=0;i<5000;i++) {
            Vector3 c=new Vector3(rnd.nextDouble()*10-5,rnd.nextDouble()*6-3,rnd.nextDouble()*10-5);
            Vector3 v=new Vector3(rnd.nextDouble()*12-6,rnd.nextDouble()*6-3,rnd.nextDouble()*12-6);
            double r=rnd.nextDouble()*0.8+0.05;
            AABB box=randomBox(rnd);
            // real public role-swap interface: Box agent moves -v against static Sphere obstacle
            io.geopath3d.geometry.BoxShape boxShape = new io.geopath3d.geometry.BoxShape(box);
            var swapped = ccd.sweep(boxShape, Transform3D.IDENTITY, v.negate(),
                    new Sphere(r), Transform3D.translation(c), ContactPolicy.ALLOW_TOUCHING);
            // Box moves -v vs static sphere at c  <=>  in box frame sphere moves +v vs static box.
            if(!swapped.supported()){uns++; continue;}
            boolean[] ovf=new boolean[1];
            RefResult rr=reference(c, v, r, box, ovf, 200000);
            if(ovf[0])refOvf++;
            if(rr.state==RefState.REFERENCE_UNCERTAIN){refUnc++; continue;}
            boolean exp=rr.state==RefState.CONTACT_PROVEN;
            boolean act=swapped.collides(ContactPolicy.ALLOW_TOUCHING);
            if(exp&&act)tp++; else if(!exp&&act)fp++; else if(exp&&!act)fn++; else tn++;
        }
        System.out.println("RoleSwap TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" UNS="+uns+" refUnc="+refUnc+" refOvf="+refOvf);
        assertEquals(0,fn,"role-swap FN must be 0");
        assertEquals(0,fp,"role-swap FP must be 0");
        assertEquals(0,uns,"benign role-swap must not be UNSUPPORTED");
        assertEquals(0,refOvf,"reference stack overflow must be 0");
        assertEquals(0,refUnc,"reference must prove every benign role-swap scene");
    }

    @Test void roleSwapSymmetryCompareAllFields() {
        // sphere agent vs box obstacle and box agent vs sphere obstacle must agree
        Vector3 c=new Vector3(-3,0,0), v=new Vector3(6,0,0);
        AABB box=AABB.of(-1,-1,-1,1,1,1);
        var s1=ccd.sweep(new Sphere(0.5), Transform3D.translation(c), v, new io.geopath3d.geometry.BoxShape(box),
                Transform3D.IDENTITY, ContactPolicy.ALLOW_TOUCHING);
        var s2=ccd.sweep(new io.geopath3d.geometry.BoxShape(box), Transform3D.IDENTITY, v.negate(),
                new Sphere(0.5), Transform3D.translation(c), ContactPolicy.ALLOW_TOUCHING);
        assertTrue(s1.supported()&&s2.supported());
        assertEquals(s1.hit(),s2.hit());
        assertEquals(s1.tContact(),s2.tContact(),1e-9);
        assertEquals(!Double.isNaN(s1.tPenetration()),!Double.isNaN(s2.tPenetration()));
        // normals should be opposite after swap
        if(s1.hit()&&s1.normal()!=null&&s2.normal()!=null){
            double dot=s1.normal().dot(s2.normal());
            assertTrue(dot < 0, "swapped normals must be opposite, dot="+dot);
        }
    }
}
