package io.geopath3d.action;

import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * PHASE-38: the allocation-light {@code resolveFast} must be bit-identical to the reference
 * {@code resolve} (same adjusted delta, same steppedUp flag) on random inputs, so the
 * zero-allocation path can never change movement results.
 */
class ResolveFastEquivalenceTest {
    @Test
    void randomInputsProduceBitIdenticalResults() {
        Random rnd = new Random(20261227L);
        double[] out = new double[3];
        int compared = 0;
        for (int i = 0; i < 5000; i++) {
            double bx0 = rnd.nextInt(5) - 2, by0 = rnd.nextInt(5), bz0 = rnd.nextInt(5) - 2;
            AABB box = AABB.of(bx0, by0, bz0, bx0 + 0.6, by0 + 1.8, bz0 + 0.6);
            List<AABB> colliders = new ArrayList<>();
            int n = rnd.nextInt(4);
            for (int k = 0; k < n; k++) {
                double x = rnd.nextInt(9) - 4, y = rnd.nextInt(5), z = rnd.nextInt(9) - 4;
                double w = 0.2 + rnd.nextDouble() * 0.8, h = 0.2 + rnd.nextDouble() * 1.5;
                colliders.add(AABB.of(x, y, z, x + w, y + h, z + w));
            }
            double dx = (rnd.nextDouble() - 0.5) * 0.8;
            double dy = (rnd.nextDouble() - 0.5) * 0.8;
            double dz = (rnd.nextDouble() - 0.5) * 0.8;
            double stepHeight = rnd.nextBoolean() ? 0.6 : 0.0;
            boolean onGround = rnd.nextBoolean();

            JumpDynamics.MoveResult ref = JumpDynamics.resolve(new Vector3(dx, dy, dz), box, colliders, stepHeight, onGround);
            double[] b = {box.minX(), box.minY(), box.minZ(), box.maxX(), box.maxY(), box.maxZ()};
            boolean stepped = JumpDynamics.resolveFast(dx, dy, dz, b, colliders, stepHeight, onGround, out);
            assertEquals(Double.doubleToLongBits(ref.adjusted.x()), Double.doubleToLongBits(out[0]), "ax i=" + i);
            assertEquals(Double.doubleToLongBits(ref.adjusted.y()), Double.doubleToLongBits(out[1]), "ay i=" + i);
            assertEquals(Double.doubleToLongBits(ref.adjusted.z()), Double.doubleToLongBits(out[2]), "az i=" + i);
            assertEquals(ref.steppedUp, stepped, "stepped i=" + i);
            compared++;
        }
        assertEquals(5000, compared);
    }
}
