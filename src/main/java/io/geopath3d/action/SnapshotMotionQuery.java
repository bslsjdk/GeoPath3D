package io.geopath3d.action;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfaceProperties;
import io.geopath3d.math.Vector3;

/**
 * PHASE-22: core EnvironmentMotionQuery over an immutable snapshot's position-indexed surface
 * properties. Vanilla block positions are resolved like Entity.getVelocityAffectingPos
 * (floor(y - 0.500001)) for friction/speed, and the feet block (floor(y)) for the jump
 * velocity multiplier; the velocity multiplier uses the post-move feet position. Any unknown
 * material yields UNKNOWN, never a default.
 */
public final class SnapshotMotionQuery implements EnvironmentMotionQuery {
    private final EnvironmentSnapshot snapshot;

    public SnapshotMotionQuery(EnvironmentSnapshot snapshot) {
        if (snapshot == null) throw new IllegalArgumentException("snapshot required");
        this.snapshot = snapshot;
    }

    @Override public Surface atFeet(Vector3 feetPosition) {
        if (feetPosition == null) return Surface.unknown("no position");
        int bx = (int) Math.floor(feetPosition.x());
        int bz = (int) Math.floor(feetPosition.z());
        int groundY = (int) Math.floor(feetPosition.y() - 0.500001);
        int feetY = (int) Math.floor(feetPosition.y());
        SurfaceProperties ground = snapshot.surfacePropertiesAt(bx, groundY, bz);
        if (!ground.known()) return Surface.unknown("no surface material at (" + bx + "," + groundY + "," + bz + ")");
        // jump velocity multiplier: vanilla reads the block at the feet position and falls back
        // to the velocity-affecting block when that multiplier is 1.0. A feet block with no
        // collected surface is air (vanilla air has multiplier 1.0), so the ground block wins.
        double jumpMult;
        if (feetY == groundY) {
            jumpMult = ground.jumpVelocityMultiplier();
        } else {
            SurfaceProperties feet = snapshot.surfacePropertiesAt(bx, feetY, bz);
            jumpMult = feet.known() && feet.jumpVelocityMultiplier() != 1.0
                    ? feet.jumpVelocityMultiplier() : ground.jumpVelocityMultiplier();
        }
        return Surface.of(ground.slipperiness(), ground.velocityMultiplier(), jumpMult);
    }

    @Override public Surface velocityMultiplierAt(Vector3 feetPositionAfterMove) {
        if (feetPositionAfterMove == null) return Surface.unknown("no position");
        int bx = (int) Math.floor(feetPositionAfterMove.x());
        int by = (int) Math.floor(feetPositionAfterMove.y());
        int bz = (int) Math.floor(feetPositionAfterMove.z());
        SurfaceProperties feet = snapshot.surfacePropertiesAt(bx, by, bz);
        // a missing feet-block surface is air (vanilla multiplier 1.0), which falls back to the
        // velocity-affecting block; the ground block itself must be known.
        double mult = feet.known() ? feet.velocityMultiplier() : 1.0;
        if (mult == 1.0) {
            int groundY = (int) Math.floor(feetPositionAfterMove.y() - 0.500001);
            SurfaceProperties ground = snapshot.surfacePropertiesAt(bx, groundY, bz);
            if (!ground.known()) return Surface.unknown("no surface material at (" + bx + "," + groundY + "," + bz + ")");
            mult = ground.velocityMultiplier();
        }
        return Surface.of(feet.known() ? feet.slipperiness() : 0.6, mult,
                feet.known() ? feet.jumpVelocityMultiplier() : 1.0);
    }
}
