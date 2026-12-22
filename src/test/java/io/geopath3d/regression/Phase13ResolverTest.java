package io.geopath3d.regression;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.*;
import io.geopath3d.geometry.*;
import io.geopath3d.math.*;
import io.geopath3d.motion.MotionState;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.path.Path;
import io.geopath3d.trajectory.*;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

/** Phase-13 §6: resolver called exactly once per unique node. */
class Phase13ResolverTest {
    private static final AABB B = AABB.of(0,-2,0,30,8,30);

    @Test void resolverCalledOncePerNode() {
        EnvironmentSnapshot env = new EnvironmentSnapshot(1, List.of(), B);
        MovementProfile mp = MovementProfile.builder("a", new BoxShape(AABB.of(-0.3,0,-0.3,0.3,1.8,0.3)))
                .maxHorizontalStep(1).build();
        Path p = Path.of(List.of(new Vector3(0,0,0), new Vector3(5,0,0), new Vector3(10,0,5)), mp, 1);
        AtomicInteger calls = new AtomicInteger();
        MotionStateResolver counting = (pos,v,t) -> { calls.incrementAndGet(); return MotionState.GROUNDED; };
        var gen = new TrajectoryGenerator(VelocityProfile.defaults(), ContactPolicy.ALLOW_TOUCHING, counting)
                .generate(p, env);
        assertEquals("GENERATED", gen.status(), gen.reason());
        int nodes = gen.trajectory().points().size();
        assertEquals(nodes, calls.get(), "resolver must be called exactly once per node");
    }

    @Test void insufficientStatesRejected() {
        List<TrajectorySegment> segs = List.of(
                TrajectorySegment.constantVelocity(Vector3.ZERO, new Vector3(1,0,0), 0, 1),
                TrajectorySegment.constantVelocity(new Vector3(1,0,0), new Vector3(1,0,0), 1, 1));
        // 2 segments -> expected 3 states; give 2 (insufficient) -> must reject, not fall back GROUNDED
        assertThrows(IllegalArgumentException.class, () -> Trajectory.ofSegments(segs, null, false, null,
                List.of(MotionState.AIRBORNE, MotionState.AIRBORNE)));
    }
}
