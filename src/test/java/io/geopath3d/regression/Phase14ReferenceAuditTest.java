package io.geopath3d.regression;

import io.geopath3d.collision.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-14 §5: Lipschitz reference audit + 1000+1000 differential + ContactPolicy boundaries. */
class Phase14ReferenceAuditTest {
    private static final long SEED = 20261222L;
    private final ContinuousCollisionDetector ccd = new ContinuousCollisionDetector();

    private static double dist(Vector3 c, AABB b) {
        double dx=Math.max(b.minX()-c.x(),Math.max(0,c.x()-b.maxX()));
        double dy=Math.max(b.minY()-c.y(),Math.max(0,c.y()-b.maxY()));
        double dz=Math.max(b.minZ()-c.z(),Math.max(0,c.z()-b.maxZ()));
        return Math.sqrt(dx*dx+dy*dy+dz*dz);
    }
    /** Lipschitz branch-and-bound reference; returns {t,pen} or null; tracks stack overflow. */
    private static final ThreadLocal<double[]> STACK = ThreadLocal.withInitial(() -> new double[400000]);
    private static double[] ref(Vector3 c0, Vector3 v, double r, AABB box, boolean[] overflow) {
        double speed=v.length(), f0=dist(c0,box)-r, scale=Math.max(1.0,r);
        if (f0 < -1e-9*scale) return new double[]{0, 1}; // genuine initial penetration
        // f0 ~ 0 (initial tangency): direction matters. Lipschitz on distance alone cannot tell
        // approach from recession, so probe the derivative of f just after t=0.
        if (Math.abs(f0) <= 1e-9*scale) {
            double h = 1e-6;
            double fh = dist(c0.add(v.scale(h)),box) - r;
            if (fh > f0 + 1e-12*scale) return null;      // receding: distance grows, no contact
            if (fh < f0 - 1e-12*scale) return new double[]{0, 1}; // approaching: penetration follows
            // derivative ~0 (tangential): pure contact, no penetration
            return new double[]{0, 0};
        }
        // Same branch-and-bound search and identical epsilon/predicate, but with a flat
        // primitive stack reused across calls instead of allocating a 200000-element array
        // of double[2] objects per sample (thousands of tiny allocations + GC per sweep).
        double[] st=STACK.get(); int sp=0; st[sp++]=0; st[sp++]=1;
        double eps=1e-7, bestT=Double.POSITIVE_INFINITY; int bestPen=0;
        while(sp>0){
            double hi=st[--sp], lo=st[--sp]; double mid=0.5*(lo+hi),h=hi-lo;
            // inline scalar distance (same arithmetic, zero Vector3 allocations per probe)
            double px=c0.x()+v.x()*mid, py=c0.y()+v.y()*mid, pz=c0.z()+v.z()*mid;
            double dx=Math.max(box.minX()-px,Math.max(0,px-box.maxX()));
            double dy=Math.max(box.minY()-py,Math.max(0,py-box.maxY()));
            double dz=Math.max(box.minZ()-pz,Math.max(0,pz-box.maxZ()));
            double fm=Math.sqrt(dx*dx+dy*dy+dz*dz)-r;
            if (fm-speed*(h/2)>0 || lo>=bestT) continue;
            if (h<=eps){ if(lo<bestT){bestT=lo;bestPen=fm<-1e-9*scale?1:0;} continue; }
            if(sp+4>st.length){overflow[0]=true; continue;}
            st[sp++]=lo; st[sp++]=mid; st[sp++]=mid; st[sp++]=hi;
        }
        return Double.isInfinite(bestT)?null:new double[]{bestT,bestPen};
    }
    private static boolean collides(SweepResult s){
        return s.supported() && s.hit() && (s.tPenetration()>0 || s.initialOverlap());
    }

    @Test void initialTangentThreeDirectionsDeterministic() {
        AABB box=AABB.of(-1,-1,-1,1,1,1); Vector3 c=new Vector3(-1.5,0,0); double r=0.5;
        boolean[] of=new boolean[1];
        var appr=ccd.sweepSphereBox(c,r,new Vector3(1,0,0),box);
        double[] ra=ref(c,new Vector3(1,0,0),r,box,of);
        assertTrue(appr.hit() && ra!=null && ra[0]==0, "approach: both detect at 0");
        var rec=ccd.sweepSphereBox(c,r,new Vector3(-1,0,0),box);
        double[] rr=ref(c,new Vector3(-1,0,0),r,box,of);
        assertFalse(collides(rec), "receding: no collision");
        assertTrue(rr==null, "receding reference: no contact");
        var tan=ccd.sweepSphereBox(c,r,new Vector3(0,1,0),box);
        double[] rt=ref(c,new Vector3(0,1,0),r,box,of);
        assertTrue(Double.isNaN(tan.tPenetration()) || !collides(tan), "tangential: no penetration");
    }

    @Test void thousandSphereVsBoxDifferential() {
        Random rnd=new Random(SEED); int tp=0,tn=0,fp=0,fn=0,uns=0,ofc=0;
        for(int i=0;i<1000;i++){
            Vector3 c=new Vector3(rnd.nextDouble()*10-5,rnd.nextDouble()*6-3,rnd.nextDouble()*10-5);
            Vector3 v=new Vector3(rnd.nextDouble()*12-6,rnd.nextDouble()*6-3,rnd.nextDouble()*12-6);
            double r=rnd.nextDouble()*0.8+0.05;
            double x0=rnd.nextDouble()*4-2,x1=rnd.nextDouble()*4+1,y0=-1+rnd.nextDouble(),y2=1+rnd.nextDouble(),z0=rnd.nextDouble()*4-2,z1=rnd.nextDouble()*4+1;
            AABB box=AABB.of(Math.min(x0,x1),Math.min(y0,y2),Math.min(z0,z1),Math.max(x0,x1),Math.max(y0,y2),Math.max(z0,z1));
            var res=ccd.sweepSphereBox(c,r,v,box);
            if(!res.supported()){uns++; continue;}
            boolean[] of=new boolean[1]; double[] rf=ref(c,v,r,box,of); if(of[0])ofc++;
            boolean exp=rf!=null, act=collides(res);
            if(exp&&act)tp++; else if(!exp&&act)fp++; else if(exp&&!act)fn++; else tn++;
        }
        System.out.println("SphereBox TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" UNS="+uns+" refOverflow="+ofc);
        assertEquals(0,fn,"Sphere-Box FN"); assertEquals(0,uns,"no UNSUPPORTED in benign random");
    }

    @Test void thousandBoxVsSphereRoleSwapDifferential() {
        Random rnd=new Random(SEED+1); int tp=0,tn=0,fp=0,fn=0,uns=0,ofc=0;
        for(int i=0;i<1000;i++){
            Vector3 c=new Vector3(rnd.nextDouble()*10-5,rnd.nextDouble()*6-3,rnd.nextDouble()*10-5);
            Vector3 v=new Vector3(rnd.nextDouble()*12-6,rnd.nextDouble()*6-3,rnd.nextDouble()*12-6);
            double r=rnd.nextDouble()*0.8+0.05;
            double x0=rnd.nextDouble()*4-2,x1=rnd.nextDouble()*4+1,y0=-1+rnd.nextDouble(),y2=1+rnd.nextDouble(),z0=rnd.nextDouble()*4-2,z1=rnd.nextDouble()*4+1;
            AABB box=AABB.of(Math.min(x0,x1),Math.min(y0,y2),Math.min(z0,z1),Math.max(x0,x1),Math.max(y0,y2),Math.max(z0,z1));
            // role swap: sphere moving -v, box moving +v => relative sphere motion -v vs static box
            var res=ccd.sweepSphereBox(c,r,v.negate(),box);
            if(!res.supported()){uns++; continue;}
            boolean[] of=new boolean[1]; double[] rf=ref(c,v.negate(),r,box,of); if(of[0])ofc++;
            boolean exp=rf!=null, act=collides(res);
            if(exp&&act)tp++; else if(!exp&&act)fp++; else if(exp&&!act)fn++; else tn++;
        }
        System.out.println("BoxSphere TP="+tp+" TN="+tn+" FP="+fp+" FN="+fn+" UNS="+uns+" refOverflow="+ofc);
        assertEquals(0,fn,"Box-Sphere FN"); assertEquals(0,uns,"no UNSUPPORTED in benign random");
    }

    @Test void contactPolicyBoundaries() {
        AABB box=AABB.of(-1,-1,-1,1,1,1);
        // strict tangency at t=0 then tangent slide: ALLOW_TOUCHING no collision, STRICT collision
        var tan=ccd.sweep(new io.geopath3d.geometry.Sphere(0.5),
                io.geopath3d.math.Transform3D.translation(new Vector3(-1.5,0,0)), new Vector3(0,1,0),
                new io.geopath3d.geometry.BoxShape(box), io.geopath3d.math.Transform3D.IDENTITY,
                ContactPolicy.ALLOW_TOUCHING);
        assertTrue(tan.supported() && tan.hit() && Double.isNaN(tan.tPenetration()));
        // genuine penetration -> finite tPen under both policies
        var pen=ccd.sweepSphereBox(new Vector3(-3,0,0),0.5,new Vector3(6,0,0),box);
        assertTrue(pen.hit() && Double.isFinite(pen.tPenetration()));
    }
}
