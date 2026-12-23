package io.geopath3d.fabric;

import io.geopath3d.action.EnvironmentMotionQuery;
import io.geopath3d.math.Vector3;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-22: live client EnvironmentMotionQuery for real-client calibration. It reads the real
 * block slipperiness/multipliers at the vanilla velocity-affecting block (floor(y - 0.500001))
 * and the feet block; unloaded chunks return UNKNOWN, never a default friction.
 * Client thread only.
 */
public final class LiveEnvironmentMotionQuery implements EnvironmentMotionQuery {
    private final ClientWorld world;
    private final FabricWorldStateSource source;

    public LiveEnvironmentMotionQuery(ClientWorld world) {
        if (world == null) throw new IllegalArgumentException("world required");
        this.world = world;
        this.source = new FabricWorldStateSource(world);
    }

    private io.geopath3d.environment.SurfaceProperties props(int x, int y, int z) {
        if (!world.isChunkLoaded(x >> 4, z >> 4)) return io.geopath3d.environment.SurfaceProperties.UNKNOWN;
        var s = source.surfacePropertiesAt(x, y, z);
        return s == null ? io.geopath3d.environment.SurfaceProperties.UNKNOWN : s;
    }

    @Override public Surface atFeet(Vector3 feet) {
        if (feet == null) return Surface.unknown("no position");
        int bx = (int) Math.floor(feet.x()), bz = (int) Math.floor(feet.z());
        int gy = (int) Math.floor(feet.y() - 0.500001);
        int fy = (int) Math.floor(feet.y());
        var ground = props(bx, gy, bz);
        if (!ground.known()) return Surface.unknown("no live surface at (" + bx + "," + gy + "," + bz + ")");
        double jumpMult = gy == fy ? ground.jumpVelocityMultiplier() : 1.0;
        if (gy != fy) {
            var feetProps = props(bx, fy, bz);
            if (feetProps.known() && feetProps.jumpVelocityMultiplier() != 1.0)
                jumpMult = feetProps.jumpVelocityMultiplier();
            else jumpMult = ground.jumpVelocityMultiplier();
        }
        return Surface.of(ground.slipperiness(), ground.velocityMultiplier(), jumpMult);
    }

    @Override public Surface velocityMultiplierAt(Vector3 feet) {
        if (feet == null) return Surface.unknown("no position");
        int bx = (int) Math.floor(feet.x()), by = (int) Math.floor(feet.y()), bz = (int) Math.floor(feet.z());
        var feetProps = props(bx, by, bz);
        double mult = feetProps.known() ? feetProps.velocityMultiplier() : 1.0;
        if (mult == 1.0) {
            int gy = (int) Math.floor(feet.y() - 0.500001);
            var ground = props(bx, gy, bz);
            if (!ground.known()) return Surface.unknown("no live surface at (" + bx + "," + gy + "," + bz + ")");
            mult = ground.velocityMultiplier();
        }
        return Surface.of(feetProps.known() ? feetProps.slipperiness() : 0.6, mult,
                feetProps.known() ? feetProps.jumpVelocityMultiplier() : 1.0);
    }

    /** Convenience for recording: live slipperiness of the velocity-affecting block, NaN if unknown. */
    public double slipperinessUnder(Vector3 feet) {
        int bx = (int) Math.floor(feet.x()), bz = (int) Math.floor(feet.z());
        int gy = (int) Math.floor(feet.y() - 0.500001);
        var p = props(bx, gy, bz);
        return p.known() ? p.slipperiness() : Double.NaN;
    }
}
