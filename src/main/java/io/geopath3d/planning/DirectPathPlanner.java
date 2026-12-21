package io.geopath3d.planning;

import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.ValidationResult;

/** Fast path: if the straight segment start->goal is legal and collision-free, return it directly. */
public final class DirectPathPlanner {
    public PathResult plan(SearchContext ctx, Vector3 start, Vector3 goal) {
        if (start == null || goal == null) throw new IllegalArgumentException("start and goal required");
        long t0 = System.nanoTime();
        SearchStatistics stats = ctx.stats();
        if (ctx.checkStop()) return fail(ctx, start, stats, t0, "cancelled or budget exceeded");
        MoveCheck startCheck = ctx.checkMove(start, start);
        if (!startCheck.allowed()) {
            ctx.finish();
            return PathResult.failure(PathStatus.START_BLOCKED, null, stats, ctx.snapshot().revision(), java.util.List.of(startCheck.reason()));
        }
        MoveCheck goalCheck = ctx.checkMove(goal, goal);
        if (!goalCheck.allowed()) {
            ctx.finish();
            return PathResult.failure(PathStatus.GOAL_BLOCKED, null, stats, ctx.snapshot().revision(), java.util.List.of(goalCheck.reason()));
        }
        if (start.distanceSquared(goal) == 0.0) {
            Path p = Path.of(java.util.List.of(start), ctx.profile(), ctx.snapshot().revision());
            ValidationResult vr = new io.geopath3d.validation.PathValidator(
                    new io.geopath3d.environment.CollisionWorld(ctx.snapshot(), new io.geopath3d.collision.CollisionDetector(),
                            io.geopath3d.collision.ContactPolicy.ALLOW_TOUCHING)).validate(p);
            if (!vr.valid()) {
                ctx.finish();
                return PathResult.failure(PathStatus.NO_PATH, p, stats, ctx.snapshot().revision(), vr.failures());
            }
            Path valid = p.withValidation(vr);
            ctx.finish();
            return PathResult.success(valid, stats, ctx.snapshot().revision(), java.util.List.of("zero-length path"));
        }
        MoveCheck direct = ctx.checkMove(start, goal);
        if (direct.allowed()) {
            Path p = Path.of(java.util.List.of(start, goal), ctx.profile(), ctx.snapshot().revision());
            // Validate with a validator built from the same profile/environment. Callers may pass their own validator;
            // here we re-run the checker's own continuous sweep as final verification (no planner state involved).
            Path validated = validateDirect(ctx, p);
            if (validated != null) {
                ctx.finish();
                return PathResult.success(validated, stats, ctx.snapshot().revision(), java.util.List.of("direct path"));
            }
        }
        ctx.finish();
        return PathResult.failure(PathStatus.NO_PATH, null, stats, ctx.snapshot().revision(), java.util.List.of("direct segment rejected: " + direct.reason()));
    }

    private Path validateDirect(SearchContext ctx, Path p) {
        if (!(ctx.checker() instanceof io.geopath3d.validation.ProfileMotionChecker pmc)) return null;
        io.geopath3d.validation.PathValidator validator = new io.geopath3d.validation.PathValidator(
                pmc.world(), new io.geopath3d.collision.ContinuousCollisionDetector(), pmc.policy());
        ValidationResult vr = validator.validate(p);
        if (!vr.valid()) return null;
        return p.withValidation(vr);
    }

    private static PathResult fail(SearchContext ctx, Vector3 start, SearchStatistics stats, long t0, String reason) {
        ctx.finish();
        return PathResult.failure(ctx.cancelled() ? PathStatus.CANCELLED : PathStatus.BUDGET_EXCEEDED, null, stats, ctx.snapshot().revision(), java.util.List.of(reason));
    }
}
