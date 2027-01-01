package io.geopath3d.api;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;

/**
 * Immutable capability matrix for adapter preflight. It exposes supported, unverified and
 * unsupported movement/vehicle capabilities with explicit reasons; unknown ids are reported as
 * absent (Optional.empty), never silently treated as supported.
 *
 * <p>The built-in matrix is the engine contract: it deliberately has no vehicle model and no
 * SWIM/CLIMB/FLY/LAVA implementation. Do not add an entry to {@link #engine()} unless the
 * corresponding engine code, tests and real-client evidence exist (see docs/CAPABILITY-MATRIX.md).
 */
public final class CapabilityMatrix {
    public static final String MOVEMENT_PREFIX = "movement.";
    public static final String VEHICLE_PREFIX = "vehicle.";
    public static final String VEHICLE_BOAT = "vehicle.boat";
    public static final String VEHICLE_MINECART = "vehicle.minecart";
    public static final String VEHICLE_HORSE = "vehicle.horse";

    private static final CapabilityMatrix ENGINE = buildEngine();

    private final Map<String, CapabilityEntry> entries;

    public CapabilityMatrix(Collection<CapabilityEntry> entries) {
        if (entries == null) throw new IllegalArgumentException("entries required");
        Map<String, CapabilityEntry> copy = new LinkedHashMap<>();
        for (CapabilityEntry e : entries) {
            if (e == null) throw new IllegalArgumentException("capability entry must not be null");
            if (copy.put(e.id(), e) != null)
                throw new IllegalArgumentException("duplicate capability id: " + e.id());
        }
        List<String> ids = new ArrayList<>(copy.keySet());
        Collections.sort(ids);
        Map<String, CapabilityEntry> sorted = new LinkedHashMap<>();
        for (String id : ids) sorted.put(id, copy.get(id));
        this.entries = Collections.unmodifiableMap(sorted);
    }

    /** The built-in engine capability matrix. */
    public static CapabilityMatrix engine() { return ENGINE; }

    /** Stable movement capability id for a {@link MovementMode} (for example movement.sprint). */
    public static String movementId(MovementMode mode) {
        if (mode == null) throw new IllegalArgumentException("mode required");
        return MOVEMENT_PREFIX + mode.name().toLowerCase(Locale.ROOT);
    }

    public Optional<CapabilityEntry> entry(String id) {
        if (id == null) return Optional.empty();
        return Optional.ofNullable(entries.get(id));
    }

    public Optional<CapabilityStatus> status(String id) {
        return entry(id).map(CapabilityEntry::status);
    }

    public Collection<CapabilityEntry> entries() { return entries.values(); }

    public List<CapabilityEntry> supported() { return withStatus(CapabilityStatus.SUPPORTED); }

    public List<CapabilityEntry> unverified() { return withStatus(CapabilityStatus.UNVERIFIED); }

    public List<CapabilityEntry> unsupported() { return withStatus(CapabilityStatus.UNSUPPORTED); }

    private List<CapabilityEntry> withStatus(CapabilityStatus status) {
        List<CapabilityEntry> out = new ArrayList<>();
        for (CapabilityEntry e : entries.values()) if (e.status() == status) out.add(e);
        return List.copyOf(out);
    }

    /** Entry for a movement mode; an absent mode is reported as empty (never supported). */
    public Optional<CapabilityEntry> movement(MovementMode mode) {
        return entry(movementId(mode));
    }

    /**
     * True only when the mode is a supported {@link PlannerRequestBuilder#mode(MovementMode)}
     * value. Action/step/fall/wait primitives and unsupported modes are false even when they
     * appear in {@link Capabilities#supportedMovementModes()}.
     */
    public boolean requestModeSupported(MovementMode mode) {
        return mode != null && Capabilities.requestModeSupported(mode);
    }

    private static CapabilityMatrix buildEngine() {
        List<CapabilityEntry> entries = new ArrayList<>();
        entries.add(new CapabilityEntry("movement.walk", CapabilityStatus.SUPPORTED,
                "ground planner request mode + per-tick action generation (WALK default)"));
        entries.add(new CapabilityEntry("movement.sprint", CapabilityStatus.SUPPORTED,
                "ground planner request mode + sprint motion factor (real-client probe v0.5.0)"));
        entries.add(new CapabilityEntry("movement.sneak", CapabilityStatus.SUPPORTED,
                "ground planner request mode + sneak profile/edge back-off (real-client probe v0.5.0)"));
        entries.add(new CapabilityEntry("movement.step_up", CapabilityStatus.SUPPORTED,
                "action/path primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.step_down", CapabilityStatus.SUPPORTED,
                "action/path primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.jump", CapabilityStatus.SUPPORTED,
                "action/path primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.fall", CapabilityStatus.SUPPORTED,
                "action/path primitive with airborne recovery (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.wait", CapabilityStatus.SUPPORTED,
                "timed-path wait primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.stop", CapabilityStatus.SUPPORTED,
                "execution/recovery braking primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.look_at", CapabilityStatus.SUPPORTED,
                "execution/interaction orientation primitive (not a PlannerRequestBuilder.mode value)"));
        entries.add(new CapabilityEntry("movement.swim", CapabilityStatus.UNSUPPORTED,
                "ground-only engine: PlayerState.groundNavigationEligible excludes inWater/swimming; "
                        + "no fluid observation contract, swim profile/action or mc-ai bridge input. "
                        + "Requires contract + real-client probe before enabling."));
        entries.add(new CapabilityEntry("movement.climb", CapabilityStatus.UNSUPPORTED,
                "no climbable-block observation contract, climb movement profile/action or bridge input. "
                        + "Requires contract + real-client probe before enabling."));
        entries.add(new CapabilityEntry("movement.fly", CapabilityStatus.UNSUPPORTED,
                "flying/elytra states are excluded by PlayerState.groundNavigationEligible; no flight "
                        + "dynamics/control model."));
        entries.add(new CapabilityEntry("movement.lava", CapabilityStatus.UNSUPPORTED,
                "inLava is excluded by PlayerState.groundNavigationEligible; no lava hazard movement model."));
        entries.add(new CapabilityEntry(VEHICLE_BOAT, CapabilityStatus.UNSUPPORTED,
                "PlayerState.passenger is rejected for ground navigation; no vehicle observation/control "
                        + "contract or boat motion model."));
        entries.add(new CapabilityEntry(VEHICLE_MINECART, CapabilityStatus.UNSUPPORTED,
                "PlayerState.passenger is rejected for ground navigation; no vehicle/rail observation "
                        + "or control contract or minecart motion model."));
        entries.add(new CapabilityEntry(VEHICLE_HORSE, CapabilityStatus.UNSUPPORTED,
                "PlayerState.passenger is rejected for ground navigation; no mounted-entity observation "
                        + "or control contract or horse motion model."));
        return new CapabilityMatrix(entries);
    }
}
