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
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.MotionChecker;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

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
    private final Map<String, Action> cache = new ConcurrentHashMap<>();
    private final boolean allowJump;

    public ActionMotionChecker(CollisionWorld world, MovementProfile profile) {
        this(world, profile, true);
    }

    public ActionMotionChecker(CollisionWorld world, MovementProfile profile, boolean allowJump) {
        if (world == null || profile == null) throw new IllegalArgumentException("world and profile required");
        if (profile.motion() == null) throw new IllegalArgumentException("profile has no motion parameters");
        Shape3D shape = profile.collisionShape();
        if (!(shape instanceof BoxShape)) throw new IllegalArgumentException("body shape must be a BoxShape");
        this.world = world;
        this.profile = profile;
        this.generator = new ActionGenerator(profile, world);
        this.support = new SupportModel(world, world.defaultPolicy());
        this.allowJump = allowJump;
    }

    public ActionGenerator generator() { return generator; }
    public CollisionWorld world() { return world; }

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
        ActionGenerator.Result res = generator.generate(from, to, allowJump);
        if (!res.ok()) return MoveCheck.reject(res.reason(), 1);
        Action action = res.action();
        cache.put(key(from, to), action);
        // PHASE-22: report the real action so the planner's node is its true terminal state.
        return MoveCheck.allow(action.cost(), 1, action);
    }

    /** Returns the action generated for the last accepted move from {@code from} to {@code to}. */
    public Action actionFor(Vector3 from, Vector3 to) {
        return cache.get(key(from, to));
    }

    /** Regenerates (or retrieves) the action for the edge; null when no valid action exists. */
    public Action checkAction(Vector3 from, Vector3 to) {
        if (from == null || to == null || from.equals(to)) return null;
        Action cached = cache.get(key(from, to));
        if (cached != null) return cached;
        ActionGenerator.Result res = generator.generate(from, to, allowJump);
        if (!res.ok()) return null;
        cache.put(key(from, to), res.action());
        return res.action();
    }

    private static String key(Vector3 from, Vector3 to) {
        return from.x() + "," + from.y() + "," + from.z() + "->" + to.x() + "," + to.y() + "," + to.z();
    }
}
