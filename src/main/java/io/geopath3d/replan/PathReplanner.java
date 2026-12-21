package io.geopath3d.replan;

import io.geopath3d.api.GeoPath3D;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.planning.*;

import java.util.ArrayList;
import java.util.List;

/**
 * Local path repair: preserves the valid prefix of a path up to the first segment invalidated by
 * an environment change, then replans only from that point to the goal. The resulting path is
 * ALWAYS revalidated in full; if local repair fails or produces an invalid path, it falls back to
 * a full replan from the original start.
 *
 * This is NOT D* Lite / LPA*: no persistent search graph is maintained (the current planner keeps
 * search state per query). It is a prefix-preserving local repair that fits the existing architecture.
 * See docs/PHASE3-REPLAN.md for the algorithm comparison and rationale.
 */
public final class PathReplanner {
    private final GeoPath3D engine;
    private final GridSpec grid;
    private final SearchAlgorithm algorithm;
    private final SearchBudget budget;

    public PathReplanner(ContactPolicy policy, GridSpec grid, SearchAlgorithm algorithm, SearchBudget budget) {
        if (grid == null || algorithm == null || budget == null) throw new IllegalArgumentException("arguments required");
        this.engine = new GeoPath3D(policy);
        this.grid = grid;
        this.algorithm = algorithm;
        this.budget = budget;
    }

    private PathResult plan(EnvironmentSnapshot env, Vector3 from, Vector3 to, io.geopath3d.movement.MovementProfile profile) {
        PlannerRequest req = engine.request()
                .start(from).goal(to).profile(profile)
                .environment(env).grid(grid).algorithm(algorithm).budget(budget).build();
        return engine.plan(req);
    }

    /** Replans against a new snapshot. Returns a fully validated path or a clearly-labelled failure. */
    public ReplanResult replan(Path oldPath, EnvironmentSnapshot newEnv) {
        if (oldPath == null || newEnv == null) return ReplanResult.noPath(-1, -1, List.of("null input"));
        io.geopath3d.movement.MovementProfile profile = oldPath.movementProfile();
        long oldRev = oldPath.environmentRevision();
        long newRev = newEnv.revision();

        // 1. geometric validation of old path against new environment (ignore revision alone):
        //    a revision bump whose geometry is unchanged must not invalidate the path.
        CollisionWorld world0 = new CollisionWorld(newEnv);
        io.geopath3d.validation.PathValidator validator0 = new io.geopath3d.validation.PathValidator(world0);
        boolean valid = validator0.validate(oldPath, true).valid();
        if (valid) return ReplanResult.alreadyValid(oldPath, newRev);

        // 2. find first invalid segment via per-segment validator
        CollisionWorld world = new CollisionWorld(newEnv);
        io.geopath3d.validation.PathValidator validator = new io.geopath3d.validation.PathValidator(world);
        List<Vector3> wp = oldPath.waypoints();
        int prefixCount = 0; // number of preserved segments
        for (int i = 0; i < oldPath.segments().size(); i++) {
            Vector3 a = wp.get(i), b = wp.get(i + 1);
            Path segPath = Path.of(List.of(a, b), profile, newRev);
            if (!validator.validate(segPath).valid()) break;
            prefixCount++;
        }
        // prefix endpoint is the last preserved waypoint
        Vector3 pivot = wp.get(prefixCount);

        // 3. local replan from pivot to goal
        PathResult local = plan(newEnv, pivot, oldPath.goal(), profile);
        if (local.success()) {
            List<Vector3> merged = new ArrayList<>(wp.subList(0, prefixCount));
            List<Vector3> localWp = local.path().waypoints();
            // The planner may snap a non-grid pivot to the nearest grid cell, losing the exact
            // pivot coordinate. Re-insert the exact pivot and the connecting segment, then let
            // the full validator decide whether the splice is legal.
            if (merged.isEmpty() || !merged.get(merged.size() - 1).equals(pivot)) {
                // No preserved prefix reaches the pivot: add it explicitly.
                merged.add(pivot);
            }
            // localWp[0] is the pivot (already present); skip it to avoid a duplicate.
            merged.addAll(localWp.subList(1, localWp.size()));
            Path mergedPath = Path.of(merged, profile, newRev);
            io.geopath3d.validation.ValidationResult vr = validator.validate(mergedPath);
            if (vr.valid()) {
                List<String> d = new ArrayList<>();
                d.add("local repair from segment " + prefixCount);
                d.add("preserved " + prefixCount + " of " + oldPath.segments().size() + " segments");
                return ReplanResult.success(mergedPath.withValidation(vr), prefixCount, oldRev, newRev, d);
            }
        }

        // 4. fallback: full replan from original start
        PathResult full = plan(newEnv, oldPath.start(), oldPath.goal(), profile);
        if (full.success()) {
            return ReplanResult.fullReplan(full.path(), oldRev, newRev,
                    List.of("local repair failed; full replan from original start"));
        }
        return ReplanResult.noPath(oldRev, newRev,
                List.of("local: " + local.status() + " / " + local.diagnostics()
                        + "; full: " + full.status() + " / " + full.diagnostics()));
    }
}
