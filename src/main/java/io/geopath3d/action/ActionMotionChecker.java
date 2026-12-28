package io.geopath3d.action;

import io.geopath3d.collision.CollisionResult;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.api.MovementMode;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.MotionChecker;


/**
 * PHASE-21: motion checker backed by the unified action model. For a profile with motion
 * parameters it generates a real macro action (WALK / STEP_UP / STEP_DOWN / JUMP / FALL) from
 * {@code from} to {@code to} using the per-tick dynamics and the real collision environment,
 * verifies it with {@link ActionTrajectoryVerifier}, and reports the cost as tick count.
 *
 * A zero-length move checks the point is free and supported. The generated action for each
 * accepted edge is retained so the planner can attach the exact trajectory to the path segment.
 */
public final class ActionMotionChecker implements MotionChecker {
    private final CollisionWorld world;
    private final MovementProfile profile;
    private final ActionGenerator generator;
    private final SupportModel support;
    /**
     * PHASE-38 step 5: primitive-keyed edge store. The check hot path used to allocate an
     * {@code EdgeKey} record (six doubles) on every check, even on a cache hit; the store keeps
     * the key bit patterns in a long array (open addressing) and stores the value (Action for a
     * success, failure reason String for a rejection). Checker instances are single-threaded
     * (they own a non-thread-safe ActionGenerator), so no concurrent map is needed.
     */
    private static final class EdgeStore {
        private long[] keys;   // stride 6: fx,fy,fz,tx,ty,tz bit patterns
        private Object[] vals; // Action or String; null = empty slot
        private int mask;
        private int size;

        EdgeStore() { keys = new long[1024 * 6]; vals = new Object[1024]; mask = 1023; }

        Object get(Vector3 from, Vector3 to) {
            double fx = from.x(), fy = from.y(), fz = from.z();
            double tx = to.x(), ty = to.y(), tz = to.z();
            int i = slot(fx, fy, fz, tx, ty, tz) & mask;
            while (true) {
                Object v = vals[i];
                if (v == null) return null;
                int o = i * 6;
                if (keys[o] == Double.doubleToLongBits(fx) && keys[o + 1] == Double.doubleToLongBits(fy)
                        && keys[o + 2] == Double.doubleToLongBits(fz)
                        && keys[o + 3] == Double.doubleToLongBits(tx) && keys[o + 4] == Double.doubleToLongBits(ty)
                        && keys[o + 5] == Double.doubleToLongBits(tz)) return v;
                i = (i + 1) & mask;
            }
        }

        void put(Vector3 from, Vector3 to, Object value) {
            if ((size + 1) * 4 > vals.length * 3) rehash();
            double fx = from.x(), fy = from.y(), fz = from.z();
            double tx = to.x(), ty = to.y(), tz = to.z();
            int i = slot(fx, fy, fz, tx, ty, tz) & mask;
            while (true) {
                Object v = vals[i];
                if (v == null) {
                    int o = i * 6;
                    keys[o] = Double.doubleToLongBits(fx); keys[o + 1] = Double.doubleToLongBits(fy);
                    keys[o + 2] = Double.doubleToLongBits(fz); keys[o + 3] = Double.doubleToLongBits(tx);
                    keys[o + 4] = Double.doubleToLongBits(ty); keys[o + 5] = Double.doubleToLongBits(tz);
                    vals[i] = value;
                    size++;
                    return;
                }
                int o = i * 6;
                if (keys[o] == Double.doubleToLongBits(fx) && keys[o + 1] == Double.doubleToLongBits(fy)
                        && keys[o + 2] == Double.doubleToLongBits(fz)
                        && keys[o + 3] == Double.doubleToLongBits(tx) && keys[o + 4] == Double.doubleToLongBits(ty)
                        && keys[o + 5] == Double.doubleToLongBits(tz)) {
                    vals[i] = value;
                    return;
                }
                i = (i + 1) & mask;
            }
        }

        private void rehash() {
            long[] oldK = keys;
            Object[] oldV = vals;
            int cap = oldV.length * 2;
            keys = new long[cap * 6];
            vals = new Object[cap];
            mask = cap - 1;
            size = 0;
            for (int i = 0; i < oldV.length; i++) {
                Object v = oldV[i];
                if (v == null) continue;
                double fx = Double.longBitsToDouble(oldK[i * 6]), fy = Double.longBitsToDouble(oldK[i * 6 + 1]);
                double fz = Double.longBitsToDouble(oldK[i * 6 + 2]), tx = Double.longBitsToDouble(oldK[i * 6 + 3]);
                double ty = Double.longBitsToDouble(oldK[i * 6 + 4]), tz = Double.longBitsToDouble(oldK[i * 6 + 5]);
                int j = slot(fx, fy, fz, tx, ty, tz) & mask;
                while (vals[j] != null) j = (j + 1) & mask;
                int o = j * 6;
                keys[o] = oldK[i * 6]; keys[o + 1] = oldK[i * 6 + 1]; keys[o + 2] = oldK[i * 6 + 2];
                keys[o + 3] = oldK[i * 6 + 3]; keys[o + 4] = oldK[i * 6 + 4]; keys[o + 5] = oldK[i * 6 + 5];
                vals[j] = v;
                size++;
            }
        }

        private static int slot(double fx, double fy, double fz, double tx, double ty, double tz) {
            long h = 0x9E3779B97F4A7C15L;
            h = mix(h, Double.doubleToLongBits(fx));
            h = mix(h, Double.doubleToLongBits(fy));
            h = mix(h, Double.doubleToLongBits(fz));
            h = mix(h, Double.doubleToLongBits(tx));
            h = mix(h, Double.doubleToLongBits(ty));
            h = mix(h, Double.doubleToLongBits(tz));
            return (int) (h ^ (h >>> 32));
        }

        private static long mix(long h, long x) {
            long z = x + 0x9E3779B97F4A7C15L;
            z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
            z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
            z = z ^ (z >>> 31);
            return h ^ z;
        }
    }

    private final EdgeStore edgeStore = new EdgeStore();
    private final ActionStats stats = new ActionStats();
    private final long snapshotRevision;
    private final boolean allowJump;
    private final MovementMode mode;

    public ActionMotionChecker(CollisionWorld world, MovementProfile profile) {
        this(world, profile, true);
    }

    public ActionMotionChecker(CollisionWorld world, MovementProfile profile, boolean allowJump) {
        this(world, profile, allowJump, MovementMode.WALK);
    }

    /**
     * PHASE-40: checker that generates actions in the given movement mode (WALK/SPRINT/SNEAK).
     * The cache is per checker instance, so different modes must use different instances.
     */
    public ActionMotionChecker(CollisionWorld world, MovementProfile profile, boolean allowJump, MovementMode mode) {
        if (world == null || profile == null) throw new IllegalArgumentException("world and profile required");
        if (profile.motion() == null) throw new IllegalArgumentException("profile has no motion parameters");
        Shape3D shape = profile.collisionShape();
        if (!(shape instanceof BoxShape)) throw new IllegalArgumentException("body shape must be a BoxShape");
        if (mode == null) throw new IllegalArgumentException("movement mode required");
        if (mode != MovementMode.WALK && mode != MovementMode.SPRINT && mode != MovementMode.SNEAK)
            throw new IllegalArgumentException("unsupported movement mode: " + mode
                    + " (checker supports WALK/SPRINT/SNEAK)");
        this.world = world;
        this.profile = profile;
        this.generator = new ActionGenerator(profile, world);
        this.generator.setStats(stats);
        this.support = new SupportModel(world, world.defaultPolicy());
        this.allowJump = allowJump;
        this.mode = mode;
        this.snapshotRevision = world.snapshot().revision();
    }

    /** PHASE-40: movement mode this checker generates actions in. */
    public MovementMode mode() { return mode; }

    public ActionGenerator generator() { return generator; }
    public CollisionWorld world() { return world; }
    /** PHASE-22: cost counters for this planning request. */
    public ActionStats stats() { return stats; }
    /** Cache lifetime: the snapshot revision this checker was bound to. */
    public long snapshotRevision() { return snapshotRevision; }

    @Override
    public MoveCheck check(Vector3 from, Vector3 to) {
        if (from == null || to == null) return MoveCheck.reject("positions required", 0);
        if (from.equals(to)) {
            CollisionResult r = world.testCollision(profile.collisionShape(), Transform3D.translation(from));
            if (!r.supported()) return MoveCheck.reject("unsupported collision: " + r.unsupportedReason(), 1);
            if (world.defaultPolicy().isCollision(r.state())) return MoveCheck.reject("position blocked", 1);
            if (profile.requiresGroundSupport() && !support.isSupported(profile, from))
                return MoveCheck.reject("position lacks ground support", 1);
            return MoveCheck.allow(0.0, 1);
        }
        long t0 = System.nanoTime();
        stats.incGenerated();
        Object cachedEdge = edgeStore.get(from, to);
        if (cachedEdge instanceof Action success) {
            stats.incSuccessCacheHit();
            return MoveCheck.allow(success.cost(), 1, success);
        }
        if (cachedEdge instanceof String failed && ActionOptimization.failureCacheEnabled()) {
            stats.incFailureCacheHit();
            return MoveCheck.reject(failed, 1);
        }
        ActionGenerator.Result res = generator.generate(from, to, allowJump, mode);
        stats.addCandidateNanos(System.nanoTime() - t0);
        if (!res.ok()) {
            stats.incRejected();
            if (ActionOptimization.failureCacheEnabled()) edgeStore.put(from, to, res.reason());
            return MoveCheck.reject(res.reason(), 1);
        }
        stats.incAccepted();
        Action action = res.action();
        edgeStore.put(from, to, action);
        // PHASE-22: report the real action so the planner's node is its true terminal state.
        return MoveCheck.allow(action.cost(), 1, action);
    }

    /** Returns the action generated for the last accepted move from {@code from} to {@code to}. */
    public Action actionFor(Vector3 from, Vector3 to) {
        if (from == null || to == null) return null;
        Object v = edgeStore.get(from, to);
        return v instanceof Action a ? a : null;
    }

    /** Regenerates (or retrieves) the action for the edge; null when no valid action exists. */
    public Action checkAction(Vector3 from, Vector3 to) {
        if (from == null || to == null || from.equals(to)) return null;
        stats.incGenerated();
        Object cachedEdge = edgeStore.get(from, to);
        if (cachedEdge instanceof Action cached) { stats.incSuccessCacheHit(); return cached; }
        if (cachedEdge instanceof String && ActionOptimization.failureCacheEnabled()) {
            stats.incFailureCacheHit();
            return null;
        }
        ActionGenerator.Result res = generator.generate(from, to, allowJump, mode);
        if (!res.ok()) {
            stats.incRejected();
            if (ActionOptimization.failureCacheEnabled()) edgeStore.put(from, to, res.reason());
            return null;
        }
        stats.incAccepted();
        edgeStore.put(from, to, res.action());
        return res.action();
    }

}
