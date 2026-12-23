package io.geopath3d.validation;

import io.geopath3d.action.ActionTrajectoryVerifier;
import io.geopath3d.collision.CollisionResult;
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
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;

import java.util.ArrayList;
import java.util.List;

/**
 * Independent path validator. Depends on collision/environment/movement/path only;
 * never on planner or optimizer. A path is valid only if start and goal are collision-free,
 * every segment is allowed by the movement profile, the swept agent shape collides with
 * nothing along each segment, and required ground support is present.
 */
public final class PathValidator {
    private final CollisionWorld world;
    private final ContinuousCollisionDetector ccd;
    private final ContactPolicy policy;
    private final SupportModel supportModel;

    public PathValidator(CollisionWorld world, ContinuousCollisionDetector ccd, ContactPolicy policy) {
        if (world == null || ccd == null || policy == null) throw new IllegalArgumentException("arguments required");
        this.world = world;
        this.ccd = ccd;
        this.policy = policy;
        this.supportModel = new SupportModel(world, policy);
    }

    public PathValidator(CollisionWorld world) {
        this(world, new ContinuousCollisionDetector(), world.defaultPolicy());
    }

    public ValidationResult validate(Path path) {
        return validate(path, false);
    }

    /**
     * Validates geometry/movement independently of the environment revision.
     * When ignoreRevision=false, a stale revision is a failure (the default guard).
     * Local replan uses ignoreRevision=true to distinguish "geometry still safe" from
     * "revision changed" (phase-2 F12: global revision over-invalidates paths).
     */
    public ValidationResult validate(Path path, boolean ignoreRevision) {
        if (path == null) return ValidationResult.fail("path is null", 0);
        List<String> failures = new ArrayList<>();
        EnvironmentSnapshot env = world.snapshot();
        if (!ignoreRevision && path.environmentRevision() != env.revision()) {
            failures.add("path environmentRevision " + path.environmentRevision() + " != snapshot " + env.revision());
        }
        MovementProfile profile = path.movementProfile();
        if (profile == null) return ValidationResult.fail("path has no movement profile", 0);
        List<Vector3> points = path.waypoints();
        if (points.isEmpty()) return ValidationResult.fail("path has no waypoints", 0);
        // start / goal validity
        if (!checkFree(env, profile, points.get(0), failures, "start")) {
            // continue to report other issues? fail fast is fine, but collect more
        }
        if (!checkFree(env, profile, points.get(points.size() - 1), failures, "goal")) {
            // collected
        }
        // world bounds
        for (int i = 0; i < points.size(); i++) {
            if (!env.worldBounds().contains(points.get(i))) {
                failures.add("waypoint " + i + " outside world bounds");
            }
        }
        // segments
        List<PathSegment> segments = path.segments();
        if (segments.size() != Math.max(0, points.size() - 1)) {
            failures.add("segment count " + segments.size() + " does not match waypoint count " + points.size());
        }
        int checked = 0;
        for (int i = 0; i < segments.size(); i++) {
            PathSegment seg = segments.get(i);
            checked++;
            Vector3 from = seg.start();
            Vector3 to = seg.end();
            Vector3 delta = to.subtract(from);
            if (seg.action() != null) {
                // PHASE-21: action segments are verified by the action trajectory verifier
                // (per-tick swept collisions in resolution order, headroom, support, boundary).
                if (profile.motion() == null) {
                    failures.add("segment " + i + " has an action but the profile has no motion parameters");
                    continue;
                }
                ActionTrajectoryVerifier.Result ar = new ActionTrajectoryVerifier(world, profile, policy).verify(seg.action());
                if (ar.status() == ActionTrajectoryVerifier.Status.UNSUPPORTED) {
                    failures.add("segment " + i + " action verification unsupported: " + ar.reason());
                } else if (!ar.valid()) {
                    failures.add("segment " + i + " action invalid: " + ar.reason());
                }
                continue;
            }
            if (!segmentAllowed(profile, delta)) {
                failures.add("segment " + i + " violates movement constraints: " + delta);
            }
            if (!checkFree(env, profile, to, failures, "segment " + i + " end")) {
                // collected
            }
            SweepResult sweep = sweepAgainstEnvironment(env, profile, from, delta);
            if (!sweep.supported()) {
                failures.add("segment " + i + " sweep unsupported: " + sweep.reason());
            } else if (sweep.collides(policy)) {
                failures.add("segment " + i + " collides (t=" + sweep.tContact() + ", initial=" + sweep.initialOverlap() + ")");
            }
            if (profile.requiresGroundSupport()) {
                double unsupported = supportModel.unsupportedFraction(profile, from, to);
                if (unsupported > 0) {
                    failures.add("segment " + i + " lacks ground support on " + (unsupported * 100) + "% of chunks");
                }
            }
        }
        if (failures.isEmpty()) return ValidationResult.ok(checked);
        return ValidationResult.fail(failures, checked);
    }

    /** A segment may span several primitive steps; validate each chunk, not only the whole delta. */
    private static boolean segmentAllowed(MovementProfile profile, Vector3 delta) {
        double horizontal = Math.hypot(delta.x(), delta.z());
        int n = 1;
        if (horizontal > profile.maxHorizontalStep()) {
            n = Math.max(n, (int) Math.ceil(horizontal / profile.maxHorizontalStep()));
        }
        double maxV = delta.y() >= 0 ? profile.maxUpStep() : profile.maxDownStep();
        if (maxV > 0 && Math.abs(delta.y()) > maxV) {
            n = Math.max(n, (int) Math.ceil(Math.abs(delta.y()) / maxV));
        }
        return profile.allowsTranslation(delta.scale(1.0 / n));
    }

    private boolean checkFree(EnvironmentSnapshot env, MovementProfile profile, Vector3 pos, List<String> failures, String label) {
        CollisionResult r = world.testCollision(profile.collisionShape(), Transform3D.translation(pos), policy);
        if (!r.supported()) {
            failures.add(label + " collision unsupported: " + r.unsupportedReason());
            return false;
        }
        if (policy.isCollision(r.state())) {
            failures.add(label + " is blocked (" + r.state() + ")");
            return false;
        }
        return true;
    }

    public SweepResult sweepAgainstEnvironment(EnvironmentSnapshot env, MovementProfile profile, Vector3 from, Vector3 delta) {
        Shape3D shape = profile.collisionShape();
        Transform3D start = Transform3D.translation(from);
        AABB swept = shape.worldBounds(start).union(shape.worldBounds(Transform3D.translation(from.add(delta))));
        for (CollisionObject o : world.queryAabb(swept)) {
            SweepResult r = ccd.sweep(shape, start, delta, o.shape(), o.transform(), policy);
            if (!r.supported()) return r;
            if (r.hit() && r.collides(policy)) return r;
        }
        return SweepResult.noHit();
    }

    /**
     * Single-point support query. Delegates to SupportModel so the probe width follows the
     * agent's real footprint (no hardcoded +-0.3) and the check uses this validator's world
     * snapshot. The env argument is kept for API compatibility but is advisory: callers that
     * need a different snapshot should construct a validator over that snapshot.
     */
    public boolean hasGroundSupport(EnvironmentSnapshot env, MovementProfile profile, Vector3 pos) {
        return supportModel.isSupported(profile, pos);
    }

    public CollisionWorld world() { return world; }
    public ContactPolicy policy() { return policy; }
    public SupportModel supportModel() { return supportModel; }
}
