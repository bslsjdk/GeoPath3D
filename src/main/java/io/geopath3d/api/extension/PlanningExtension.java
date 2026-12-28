package io.geopath3d.api.extension;

import io.geopath3d.action.ActionKind;
import io.geopath3d.api.MovementMode;
import io.geopath3d.api.PlannerRequest;
import io.geopath3d.planning.PathResult;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.GoalType;

import java.util.Set;

/**
 * PHASE-39 (stage 7): extension point for third-party planning capabilities.
 *
 * <p>A plugin (or the mc-ai adapter acting on a plugin's behalf) can implement this interface
 * and register it with {@link io.geopath3d.api.GeoPath3D} without changing engine code. An
 * extension can:
 * <ul>
 *   <li>resolve goal specs of the {@link GoalType}s it declares — the extension resolver runs
 *       before the built-in {@code GoalResolver} for those types (e.g. a plugin-defined region
 *       selection or custom-geometry semantics);</li>
 *   <li>declare additional capabilities that are merged into
 *       {@link io.geopath3d.api.GeoPath3D#capabilities()} (movement modes, action kinds, plan
 *       kinds) so adapters and the program compiler can discover them.</li>
 * </ul>
 *
 * <p>Contract for implementations: an extension must only declare capabilities it actually
 * implements; {@link #resolveGoal} must return {@code null} when it does not handle the spec
 * (the built-in resolver then runs); a non-null resolution must have the same
 * {@link GoalResolution#type()} as the spec. Extensions are consulted in registration order and
 * must be pure with respect to the immutable {@link GoalContext} snapshot.
 */
public interface PlanningExtension {
    /** Stable unique identifier (e.g. {@code "myplugin.region-nearest"}). */
    String id();

    /** Extension version (informational, merged into the capability report). */
    default String version() { return "1"; }

    /** Goal types whose resolution this extension may take over (or fall back for). */
    default Set<GoalType> goalTypes() { return Set.of(); }

    /** Additional movement modes this extension provides (merged into capabilities). */
    default Set<MovementMode> movementModes() { return Set.of(); }

    /** Additional action kinds this extension provides (merged into capabilities). */
    default Set<ActionKind> actionKinds() { return Set.of(); }

    /** Additional plan kinds this extension provides (merged into capabilities). */
    default Set<String> planKinds() { return Set.of(); }

    /**
     * Resolves a goal spec for a declared goal type. Returns {@code null} when the extension
     * does not handle this spec (the built-in resolver is used).
     */
    default GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) { return null; }

    /**
     * Plans a request for a plan kind declared by {@link #planKinds()}. Extensions declaring
     * the kind are consulted in registration order; {@code null} means "not handled, try the
     * next one". The returned result must belong to the request snapshot: when it is a success
     * its path must be non-null, carry {@code ValidationStatus.VALID} for the request snapshot
     * revision, and pass the facade's independent revalidation (invalid results are reported
     * as INTERNAL_ERROR, never as executable). The facade wraps the result into a
     * {@link io.geopath3d.api.PlanOutput} envelope (planId, protocol version, preconditions,
     * expected state, gate checks).
     */
    default PathResult plan(String planKind, PlannerRequest request) { return null; }
}
