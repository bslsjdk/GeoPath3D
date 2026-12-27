package io.geopath3d.action;

import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.environment.SurfacePropertyMap;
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
    // PHASE-38: one-entry caches keyed by the queried position. Planning asks for the same
    // position repeatedly (every candidate of a state starts at the same feet position); the
    // query is a pure function of the immutable snapshot, so returning the same immutable
    // Surface for the same position is safe. The query is used by a single planner thread.
    private double lastFeetX = Double.NaN, lastFeetY, lastFeetZ;
    private Surface lastFeet;
    private double lastVelX = Double.NaN, lastVelY, lastVelZ;
    private Surface lastVel;

    // PHASE-38 step 3b: direct-mapped block-coordinate caches. The query result depends only on
    // the block coordinates (and the snapshot is immutable), so the same Surface can be returned
    // for repeated visits of the same block without allocating a new Surface per tick. The
    // one-entry exact-position caches above are kept as a fast path for repeated same-position
    // queries; these block caches catch the common case of moving within the same block row.
    private static final int CACHE_MASK = 1023;
    private final long[] feetKeys = new long[CACHE_MASK + 1];
    private final Surface[] feetVals = new Surface[CACHE_MASK + 1];
    private final boolean[] feetUsed = new boolean[CACHE_MASK + 1];
    private final long[] velKeys = new long[CACHE_MASK + 1];
    private final Surface[] velVals = new Surface[CACHE_MASK + 1];
    private final boolean[] velUsed = new boolean[CACHE_MASK + 1];

    public SnapshotMotionQuery(EnvironmentSnapshot snapshot) {
        if (snapshot == null) throw new IllegalArgumentException("snapshot required");
        this.snapshot = snapshot;
    }

    @Override public Surface atFeet(Vector3 feetPosition) {
        if (feetPosition == null) return Surface.unknown("no position");
        if (feetPosition.x() == lastFeetX && feetPosition.y() == lastFeetY
                && feetPosition.z() == lastFeetZ && lastFeet != null) return lastFeet;
        lastFeetX = feetPosition.x(); lastFeetY = feetPosition.y(); lastFeetZ = feetPosition.z();
        lastFeet = computeAtFeet(feetPosition.x(), feetPosition.y(), feetPosition.z());
        return lastFeet;
    }

    @Override public Surface atFeet(double x, double y, double z) {
        if (x == lastFeetX && y == lastFeetY && z == lastFeetZ && lastFeet != null) return lastFeet;
        lastFeetX = x; lastFeetY = y; lastFeetZ = z;
        lastFeet = computeAtFeet(x, y, z);
        return lastFeet;
    }

    private Surface computeAtFeet(double x, double y, double z) {
        int bx = (int) Math.floor(x);
        int bz = (int) Math.floor(z);
        int groundY = (int) Math.floor(y - 0.500001);
        int feetY = (int) Math.floor(y);
        long key = SurfacePropertyMap.pack(bx, groundY, bz) * 31 + (feetY == groundY ? 0 : 1);
        int slot = (int) (key ^ (key >>> 32)) & CACHE_MASK;
        if (feetUsed[slot] && feetKeys[slot] == key) return feetVals[slot];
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
        Surface result = Surface.of(ground.slipperiness(), ground.velocityMultiplier(), jumpMult);
        feetUsed[slot] = true;
        feetKeys[slot] = key;
        feetVals[slot] = result;
        return result;
    }

    @Override public Surface velocityMultiplierAt(Vector3 feetPositionAfterMove) {
        if (feetPositionAfterMove == null) return Surface.unknown("no position");
        if (feetPositionAfterMove.x() == lastVelX && feetPositionAfterMove.y() == lastVelY
                && feetPositionAfterMove.z() == lastVelZ && lastVel != null) return lastVel;
        lastVelX = feetPositionAfterMove.x(); lastVelY = feetPositionAfterMove.y();
        lastVelZ = feetPositionAfterMove.z();
        lastVel = computeVelocityMultiplierAt(feetPositionAfterMove.x(), feetPositionAfterMove.y(),
                feetPositionAfterMove.z());
        return lastVel;
    }

    @Override public Surface velocityMultiplierAt(double x, double y, double z) {
        if (x == lastVelX && y == lastVelY && z == lastVelZ && lastVel != null) return lastVel;
        lastVelX = x; lastVelY = y; lastVelZ = z;
        lastVel = computeVelocityMultiplierAt(x, y, z);
        return lastVel;
    }

    private Surface computeVelocityMultiplierAt(double x, double y, double z) {
        int bx = (int) Math.floor(x);
        int by = (int) Math.floor(y);
        int bz = (int) Math.floor(z);
        int groundY = (int) Math.floor(y - 0.500001);
        long key = SurfacePropertyMap.pack(bx, by, bz) * 31 + (groundY == by ? 0 : 1);
        int slot = (int) (key ^ (key >>> 32)) & CACHE_MASK;
        if (velUsed[slot] && velKeys[slot] == key) return velVals[slot];
        SurfaceProperties feet = snapshot.surfacePropertiesAt(bx, by, bz);
        // a missing feet-block surface is air (vanilla multiplier 1.0), which falls back to the
        // velocity-affecting block; the ground block itself must be known.
        double mult = feet.known() ? feet.velocityMultiplier() : 1.0;
        if (mult == 1.0) {
            SurfaceProperties ground = snapshot.surfacePropertiesAt(bx, groundY, bz);
            if (!ground.known()) return Surface.unknown("no surface material at (" + bx + "," + groundY + "," + bz + ")");
            mult = ground.velocityMultiplier();
        }
        Surface result = Surface.of(feet.known() ? feet.slipperiness() : 0.6, mult,
                feet.known() ? feet.jumpVelocityMultiplier() : 1.0);
        velUsed[slot] = true;
        velKeys[slot] = key;
        velVals[slot] = result;
        return result;
    }
}
