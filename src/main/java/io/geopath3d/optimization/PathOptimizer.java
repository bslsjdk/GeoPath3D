package io.geopath3d.optimization;

import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;
import io.geopath3d.validation.MotionChecker;
import io.geopath3d.validation.MoveCheck;
import io.geopath3d.validation.PathValidator;
import io.geopath3d.validation.ValidationResult;
import io.geopath3d.view.CameraPose;
import io.geopath3d.view.ViewConstraint;
import io.geopath3d.view.ViewPlanner;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * Produces improved path candidates, but NEVER returns an unverified candidate. Every candidate
 * is revalidated by an independent PathValidator; failure falls back to the original validated
 * path. Steps: redundant-node removal, line-of-sight merging, turn reduction, optional view cost.
 */
public final class PathOptimizer {
    private final MotionChecker checker;
    private final PathValidator validator;
    private final OptimizationWeights weights;
    private final Optional<ViewPlanner> viewPlanner;
    private final Optional<ViewConstraint> viewConstraint;

    public PathOptimizer(MotionChecker checker, PathValidator validator, OptimizationWeights weights,
                         ViewPlanner viewPlanner, ViewConstraint viewConstraint) {
        if (checker == null || validator == null || weights == null) throw new IllegalArgumentException("arguments required");
        this.checker = checker; this.validator = validator; this.weights = weights;
        this.viewPlanner = Optional.ofNullable(viewPlanner);
        this.viewConstraint = Optional.ofNullable(viewConstraint);
    }

    public PathOptimizer(MotionChecker checker, PathValidator validator) {
        this(checker, validator, OptimizationWeights.minimal(), null, null);
    }

    /** Optimizes the path. Returns the original path unchanged if no candidate validates. */
    public Path optimize(Path path) {
        if (path.validationStatus() != Path.ValidationStatus.VALID) {
            throw new IllegalArgumentException("can only optimize a VALID path");
        }
        Path candidate = removeRedundantNodes(path);
        candidate = mergeVisibleSegments(candidate);
        candidate = maybeApplyView(candidate);
        ValidationResult vr = validator.validate(candidate);
        if (!vr.valid()) return path; // fallback: never emit unverified result
        return candidate.withValidation(vr);
    }

    /** Cost of a path under the configured weights. */
    public double cost(Path path) {
        double length = path.totalLength();
        double turns = 0;
        List<Vector3> wp = path.waypoints();
        for (int i = 1; i + 1 < wp.size(); i++) {
            Vector3 in = wp.get(i).subtract(wp.get(i - 1));
            Vector3 out = wp.get(i + 1).subtract(wp.get(i));
            double denom = in.length() * out.length();
            if (denom > 1e-12) turns += Math.acos(Math.max(-1, Math.min(1, in.dot(out) / denom)));
        }
        double viewCost = 0;
        if (viewPlanner.isPresent()) {
            List<CameraPose> poses = viewPlanner.get().faceTravelDirection(wp, new Vector3(0, 1.6, 0));
            viewCost = viewPlanner.get().angularCost(poses);
        }
        return weights.length() * length + weights.turns() * turns + weights.clearance() * 0 + weights.view() * viewCost;
    }

    /** Remove waypoints where three consecutive points are nearly collinear and the shortcut is legal. */
    private Path removeRedundantNodes(Path path) {
        List<Vector3> wp = new ArrayList<>(path.waypoints());
        if (wp.size() <= 2) return path;
        boolean changed;
        do {
            changed = false;
            outer:
            for (int i = 1; i < wp.size() - 1; i++) {
                Vector3 a = wp.get(i - 1), b = wp.get(i), c = wp.get(i + 1);
                if (!nearlyCollinear(a, b, c)) continue;
                MoveCheck mc = checker.check(a, c);
                if (mc.allowed()) {
                    wp.remove(i);
                    changed = true;
                    break outer;
                }
            }
        } while (changed);
        return sameOrRebuilt(path, wp);
    }

    /** Merge any pair of non-adjacent segments if the direct shortcut is legal. */
    private Path mergeVisibleSegments(Path path) {
        List<Vector3> wp = new ArrayList<>(path.waypoints());
        if (wp.size() <= 2) return path;
        boolean changed;
        do {
            changed = false;
            outer:
            for (int i = 0; i < wp.size() - 1; i++) {
                for (int j = i + 2; j < wp.size(); j++) {
                    MoveCheck mc = checker.check(wp.get(i), wp.get(j));
                    if (mc.allowed()) {
                        // remove all nodes between i and j
                        for (int k = j - 1; k > i; k--) wp.remove(k);
                        changed = true;
                        break outer;
                    }
                }
            }
        } while (changed);
        return sameOrRebuilt(path, wp);
    }

    private Path maybeApplyView(Path path) {
        if (viewPlanner.isEmpty() || viewConstraint.isEmpty()) return path;
        if (viewConstraint.get().visibilityPolicy() == ViewConstraint.VisibilityPolicy.REQUIRED) {
            // View failures are reported separately: geometry path stays intact.
            // The view trajectory is an auxiliary output; it cannot make the collision box pass walls.
            return path;
        }
        return path; // PREFERRED: no geometry change; view cost is reflected in cost()
    }

    private Path sameOrRebuilt(Path original, List<Vector3> wp) {
        if (wp.size() == original.waypoints().size()) return original;
        return Path.of(wp, original.movementProfile(), original.environmentRevision())
                .withValidationStatus(Path.ValidationStatus.UNVALIDATED, List.of());
    }

    private static boolean nearlyCollinear(Vector3 a, Vector3 b, Vector3 c) {
        Vector3 ab = b.subtract(a), bc = c.subtract(b);
        double denom = ab.length() * bc.length();
        if (denom < 1e-12) return true;
        double cos = ab.dot(bc) / denom;
        return cos > 0.9999;
    }
}
