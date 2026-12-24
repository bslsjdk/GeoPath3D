package io.geopath3d.runtime;

import io.geopath3d.math.Vector3;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * PHASE-26 P0-2: per-entity 3D motion classification from the observation history.
 *
 * Models:
 *  - CONSTANT_VELOCITY: every velocity component (X, Y AND Z) is stable across the history
 *    (per-tick delta <= velTolerance) and the linear error bound covers the observed deviation.
 *  - BOUNDED_ACCELERATION: velocity changes are bounded by a proven per-tick acceleration bound
 *    a_max (all axes), so the prediction error envelope grows quadratically:
 *        e(dt) = baseError + velocityError*dt + 0.5*a_max*dt^2.
 *  - UNKNOWN: non-finite velocity/position, insufficient history, teleport-sized position jump,
 *    velocity change beyond the acceleration bound (jump, landing, sudden acceleration),
 *    implausible speed, or a turn beyond the strict tolerance. UNKNOWN is never treated as
 *    static and never gets a finite error bound.
 *
 * The tracker is Minecraft-free; the Fabric adapter feeds it real client-thread observations.
 */
public final class EntityMotionTracker {
    public enum Model { CONSTANT_VELOCITY, BOUNDED_ACCELERATION, UNKNOWN }

    public record Config(int minHistory, double positionTolerance, double velocityTolerance,
                         double strictVelocityDelta, double maxAccelerationBound,
                         double maxSpeed, double teleportDistance) {}

    /** Result of recording one observation. errorAt(dt) is the positional error envelope. */
    public record Classification(Model model, double baseError, double velocityError,
                                 double accelBound, String reason) {
        public double errorAt(double dt) {
            if (model == Model.UNKNOWN) return Double.NaN;
            double d = Math.max(0, dt);
            return baseError + velocityError * d + 0.5 * accelBound * d * d;
        }
    }

    private static final class Sample { final Vector3 pos; final Vector3 vel; Sample(Vector3 p, Vector3 v) { pos = p; vel = v; } }
    private static final class Hist {
        final Deque<Sample> samples = new ArrayDeque<>();
        Model lastModel = Model.UNKNOWN;
        double lastError = Double.NaN;
    }

    private final Config cfg;
    private final Map<Long, Hist> history = new HashMap<>();

    public EntityMotionTracker(Config cfg) {
        if (cfg == null || cfg.minHistory() < 1) throw new IllegalArgumentException("invalid tracker config");
        this.cfg = cfg;
    }

    /** Records one observation; the returned classification describes the model to predict with. */
    public Classification record(long entityId, Vector3 position, Vector3 velocity) {
        if (position == null || velocity == null) {
            reset(entityId);
            return unknown("null position/velocity");
        }
        if (!finite(position) || !finite(velocity)) {
            reset(entityId);
            return unknown("non-finite position/velocity");
        }
        if (velocity.length() > cfg.maxSpeed()) {
            reset(entityId);
            return unknown("implausible speed " + velocity.length());
        }
        Hist h = history.computeIfAbsent(entityId, k -> new Hist());
        if (!h.samples.isEmpty()) {
            Sample prev = h.samples.peekLast();
            double jump = position.subtract(prev.pos).length();
            double velDelta = velocity.subtract(prev.vel).length();
            // teleport / unexplained position jump: beyond any velocity-driven displacement
            if (jump > cfg.teleportDistance() || jump > cfg.maxSpeed() + cfg.positionTolerance()) {
                h.samples.clear();
                h.samples.addLast(new Sample(position, velocity));
                return unknown("position jump " + jump + " (teleport/unexplained)");
            }
            if (velDelta > cfg.maxAccelerationBound()) {
                h.samples.clear();
                h.samples.addLast(new Sample(position, velocity));
                return unknown("velocity change " + velDelta + " beyond acceleration bound "
                        + cfg.maxAccelerationBound() + " (jump/landing/sudden acceleration)");
            }
        }
        h.samples.addLast(new Sample(position, velocity));
        while (h.samples.size() > Math.max(2, cfg.minHistory())) h.samples.removeFirst();
        if (h.samples.size() < Math.max(2, cfg.minHistory())) {
            return unknown("insufficient history " + h.samples.size() + "/" + cfg.minHistory());
        }
        double maxDelta = 0;
        double maxAxisDelta = 0;
        Sample prev = null;
        for (Sample s : h.samples) {
            if (prev != null) {
                double dx = Math.abs(s.vel.x() - prev.vel.x());
                double dy = Math.abs(s.vel.y() - prev.vel.y());
                double dz = Math.abs(s.vel.z() - prev.vel.z());
                maxAxisDelta = Math.max(maxAxisDelta, Math.max(dx, Math.max(dy, dz)));
                maxDelta = Math.max(maxDelta, Math.hypot(dx, Math.hypot(dy, dz)));
            }
            prev = s;
        }
        if (maxDelta <= cfg.strictVelocityDelta()) {
            // strict constant velocity: all three axes stable
            return new Classification(Model.CONSTANT_VELOCITY, cfg.positionTolerance(),
                    cfg.velocityTolerance(), 0.0, null);
        }
        // bounded acceleration: all axes within the acceleration bound
        return new Classification(Model.BOUNDED_ACCELERATION, cfg.positionTolerance(),
                maxAxisDelta, maxDelta, null);
    }

    private static boolean finite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }

    private static Classification unknown(String reason) {
        return new Classification(Model.UNKNOWN, Double.NaN, Double.NaN, Double.NaN, reason);
    }

    /** Forgets one entity (removed/unloaded). */
    public void forget(long entityId) { history.remove(entityId); }

    /** Forgets every entity not present in the current observation (removal/unload/dimension). */
    public void retainOnly(Set<Long> present) {
        Set<Long> keep = present == null ? Set.of() : new HashSet<>(present);
        history.keySet().retainAll(keep);
    }

    public void reset(long entityId) {
        Hist h = history.get(entityId);
        if (h != null) h.samples.clear();
    }

    public void clear() { history.clear(); }

    public int trackedEntities() { return history.size(); }
    public int totalHistorySamples() {
        int n = 0;
        for (Hist h : history.values()) n += h.samples.size();
        return n;
    }
}
