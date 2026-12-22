package io.geopath3d.validation;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.collision.SweepResult;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;

/**
 * Straight-line motion checker: splits a line into primitive-sized chunks (each within the
 * profile's horizontal/vertical/slope limits), then sweeps the agent's collision shape along
 * every chunk against the environment. No endpoint-only shortcut is used.
 */
public final class ProfileMotionChecker implements MotionChecker {
    private final CollisionWorld world;
    private final ContinuousCollisionDetector ccd;
    private final MovementProfile profile;
    private final ContactPolicy policy;
    private final long maxCollisionChecks; // 0 = unlimited
    private final SupportModel supportModel;

    public ProfileMotionChecker(CollisionWorld world, ContinuousCollisionDetector ccd, MovementProfile profile,
                                ContactPolicy policy, long maxCollisionChecks) {
        if (world == null || ccd == null || profile == null || policy == null) throw new IllegalArgumentException("arguments required");
        this.world = world; this.ccd = ccd; this.profile = profile; this.policy = policy;
        this.maxCollisionChecks = maxCollisionChecks;
        this.supportModel = new SupportModel(world, policy);
    }

    public ProfileMotionChecker(CollisionWorld world, MovementProfile profile, ContactPolicy policy) {
        this(world, new ContinuousCollisionDetector(), profile, policy, 0);
    }

    public MovementProfile profile() { return profile; }
    public CollisionWorld world() { return world; }
    public ContactPolicy policy() { return policy; }

    @Override
    public MoveCheck check(Vector3 from, Vector3 to) {
        Vector3 delta = to.subtract(from);
        int checks = 0;
        double horizontal = Math.hypot(delta.x(), delta.z());
        double vertical = Math.abs(delta.y());
        if (horizontal == 0 && vertical == 0) {
            CollisionResultHolder holder = checkPoint(from, checks);
            return holder.result;
        }
        int n = 1;
        if (horizontal > profile.maxHorizontalStep()) {
            n = Math.max(n, (int) Math.ceil(horizontal / profile.maxHorizontalStep()));
        }
        double maxV = delta.y() >= 0 ? profile.maxUpStep() : profile.maxDownStep();
        if (maxV > 0 && vertical > maxV) n = Math.max(n, (int) Math.ceil(vertical / maxV));
        else if (maxV == 0 && vertical > 0) return MoveCheck.reject("vertical movement not allowed", 0);
        // slope check on full delta and chunks
        if (!profile.allowsTranslation(delta.scale(1.0 / n))) {
            return MoveCheck.reject("movement exceeds profile constraints", 0);
        }
        Vector3 chunk = delta.scale(1.0 / n);
        Vector3 cursor = from;
        EnvironmentSnapshot env = world.snapshot();
        for (int i = 0; i < n; i++) {
            Vector3 next = cursor.add(chunk);
            if (maxCollisionChecks > 0 && checks >= maxCollisionChecks) return MoveCheck.reject("collision check budget exceeded", checks);
            // endpoint free check (also catches start blocked on first chunk)
            io.geopath3d.collision.CollisionResult endState = world.testCollision(profile.collisionShape(), Transform3D.translation(next), policy);
            checks++;
            if (!endState.supported()) return MoveCheck.reject("unsupported collision: " + endState.unsupportedReason(), checks);
            if (policy.isCollision(endState.state())) return MoveCheck.reject("endpoint blocked", checks);
            Shape3D shape = profile.collisionShape();
            Transform3D start = Transform3D.translation(cursor);
            AABB swept = shape.worldBounds(start).union(shape.worldBounds(Transform3D.translation(next)));
            for (CollisionObject o : world.queryAabb(swept)) {
                checks++;
                if (maxCollisionChecks > 0 && checks > maxCollisionChecks) return MoveCheck.reject("collision check budget exceeded", checks);
                SweepResult r = ccd.sweep(shape, start, chunk, o.shape(), o.transform(), policy);
                if (!r.supported()) return MoveCheck.reject("unsupported sweep: " + r.reason(), checks);
                if (r.hit() && r.collides(policy)) return MoveCheck.reject("swept collision", checks);
            }
            // PHASE-16: keep planning and validation consistent for ground-support profiles.
            // PathValidator rejects a segment whose chunks lack support; if the planner's checker
            // ignored support it could return a path that independent revalidation rejects
            // (INTERNAL_ERROR). Check support at each chunk start, matching PathValidator's
            // unsupportedFraction sampling (i=0..n-1).
            if (profile.requiresGroundSupport() && !supportModel.isSupported(profile, cursor)) {
                return MoveCheck.reject("position lacks ground support", checks);
            }
            cursor = next;
        }
        if (profile.requiresGroundSupport() && !supportModel.isSupported(profile, cursor)) {
            return MoveCheck.reject("endpoint lacks ground support", checks);
        }
        return MoveCheck.allow(delta.length(), checks);
    }

    private record CollisionResultHolder(MoveCheck result) {}

    private CollisionResultHolder checkPoint(Vector3 p, int checks) {
        io.geopath3d.collision.CollisionResult r = world.testCollision(profile.collisionShape(), Transform3D.translation(p), policy);
        checks++;
        if (!r.supported()) return new CollisionResultHolder(MoveCheck.reject("unsupported collision: " + r.unsupportedReason(), checks));
        if (policy.isCollision(r.state())) return new CollisionResultHolder(MoveCheck.reject("position blocked", checks));
        return new CollisionResultHolder(MoveCheck.allow(0.0, checks));
    }
}
