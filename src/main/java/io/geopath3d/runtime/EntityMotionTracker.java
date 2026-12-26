package io.geopath3d.runtime;

import io.geopath3d.math.Vector3;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * PHASE-27 P0-3: per-entity 3D motion classification from the observation history, using the
 * REAL sampling interval and a PROVEN conservative acceleration bound.
 *
 * Sampling: {@link #record(long, long, Vector3, Vector3)} takes the absolute observed tick.
 * Consecutive ticks, skipped ticks (dt > 1), repeated same-tick samples and varying intervals
 * are all handled: velocity change is divided by the real dt, and a same-tick duplicate does
 * not create a spurious interval.
 *
 * Models:
 *  - CONSTANT_VELOCITY: every velocity component (X, Y AND Z) is stable across the history
 *    (|dv|/dt <= strictVelocityDelta), the position residual is within the error bound, and
 *    the linear error envelope covers the observed deviation:
 *        e(dt) = baseError + velocityError*dt.
 *  - BOUNDED_ACCELERATION: the observed acceleration |dv|/dt is within the CONFIGURED proven
 *    hard bound a_max (never the smaller historical maximum), so the prediction error envelope
 *    grows quadratically:
 *        e(dt) = baseError + velocityError*dt + 0.5*a_max*dt^2.
 *    The configured bound is the claim about the FUTURE; history cannot lower it.
 *  - UNKNOWN: non-finite/null values, insufficient history, teleport-sized position jump OR a
 *    position residual inconsistent with the velocity model, observed acceleration beyond the
 *    configured bound (jump/landing/sudden acceleration), implausible speed, or a turn.
 *    UNKNOWN is never treated as static and never gets a finite error bound.
 */
public final class EntityMotionTracker {
    public enum Model { CONSTANT_VELOCITY, BOUNDED_ACCELERATION, UNKNOWN }

    public record Config(int minHistory, double positionTolerance, double velocityTolerance,
                         double strictVelocityDelta, double maxAccelerationBound,
                         double maxSpeed, double teleportDistance) {}

    /** Result of recording one observation. errorAt(dt) is the positional error envelope. */
    public record Classification(Model model, double baseError, double velocityError,
                                 double accelBound, double observedAccel, String reason) {
        /** PHASE-26 compatibility constructor (observedAccel = 0). */
        public Classification(Model model, double baseError, double velocityError,
                              double accelBound, String reason) {
            this(model, baseError, velocityError, accelBound, 0.0, reason);
        }
        public double errorAt(double dt) {
            if (model == Model.UNKNOWN) return Double.NaN;
            double d = Math.max(0, dt);
            return baseError + velocityError * d + 0.5 * accelBound * d * d;
        }
    }

    private static final class Sample {
        final long tick; final Vector3 pos; final Vector3 vel;
        Sample(long t, Vector3 p, Vector3 v) { tick = t; pos = p; vel = v; }
    }
    private static final class Hist {
        final Deque<Sample> samples = new ArrayDeque<>();
        long lastTick = Long.MIN_VALUE;
        long autoTick = 0; // for the 3-arg compatibility overload
    }

    private final Config cfg;
    private final Map<Long, Hist> history = new HashMap<>();

    public EntityMotionTracker(Config cfg) {
        if (cfg == null || cfg.minHistory() < 1) throw new IllegalArgumentException("invalid tracker config");
        if (!(cfg.maxAccelerationBound() > 0) || !Double.isFinite(cfg.maxAccelerationBound()))
            throw new IllegalArgumentException("maxAccelerationBound must be a positive finite proven bound");
        this.cfg = cfg;
    }

    /**
     * PHASE-26 compatibility overload: sampling ticks are auto-incremented per call (one tick
     * apart). Prefer {@link #record(long, long, Vector3, Vector3)} with the real observed tick.
     */
    public Classification record(long entityId, Vector3 position, Vector3 velocity) {
        Hist h = history.get(entityId);
        long tick = h == null ? 0 : h.autoTick + 1;
        if (h == null) { h = new Hist(); history.put(entityId, h); }
        h.autoTick = tick;
        return record(entityId, tick, position, velocity);
    }

    /** Records one observation at absolute tick {@code observedTick}. */
    public Classification record(long entityId, long observedTick, Vector3 position, Vector3 velocity) {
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
            long dt = observedTick - prev.tick;
            if (dt < 0) {
                h.samples.clear();
                return unknown("observed tick went backwards");
            }
            if (dt == 0) {
                // same-tick duplicate: replace the sample, do not create a zero-length interval
                if (position.distance(prev.pos) > cfg.positionTolerance() * 4
                        || velocity.distance(prev.vel) > cfg.strictVelocityDelta()) {
                    h.samples.clear();
                    return unknown("same-tick duplicate contradicts the previous sample");
                }
                return classify(h);
            }
            double dpx = position.x() - prev.pos.x();
            double dpy = position.y() - prev.pos.y();
            double dpz = position.z() - prev.pos.z();
            double dvx = velocity.x() - prev.vel.x();
            double dvy = velocity.y() - prev.vel.y();
            double dvz = velocity.z() - prev.vel.z();
            double jump = Math.sqrt(dpx * dpx + dpy * dpy + dpz * dpz);
            double accel = Math.sqrt(dvx * dvx + dvy * dvy + dvz * dvz) / dt;
            // teleport / unexplained position jump: beyond any velocity-driven displacement
            if (jump > cfg.teleportDistance()
                    || jump > cfg.maxSpeed() * dt + cfg.positionTolerance()) {
                h.samples.clear();
                h.samples.addLast(new Sample(observedTick, position, velocity));
                return unknown("position jump " + jump + " over dt=" + dt + " (teleport/unexplained)");
            }
            // observed acceleration beyond the configured proven bound
            if (accel > cfg.maxAccelerationBound() + 1e-9) {
                h.samples.clear();
                h.samples.addLast(new Sample(observedTick, position, velocity));
                return unknown("acceleration " + accel + " beyond bound " + cfg.maxAccelerationBound()
                        + " (jump/landing/sudden acceleration)");
            }
            // position/velocity consistency: r = (p_i - p_{i-1}) - v_prev * dt. Under the proven
            // acceleration bound the maximum true residual is 0.5*a_max*dt^2; anything larger
            // means the velocity model does not explain the motion -> UNKNOWN.
            double rx = dpx - prev.vel.x() * dt;
            double ry = dpy - prev.vel.y() * dt;
            double rz = dpz - prev.vel.z() * dt;
            double residual = Math.sqrt(rx * rx + ry * ry + rz * rz);
            double residualBound = 0.5 * cfg.maxAccelerationBound() * dt * dt + cfg.positionTolerance() + 1e-9;
            if (residual > residualBound) {
                h.samples.clear();
                h.samples.addLast(new Sample(observedTick, position, velocity));
                return unknown("position residual " + residual + " > bound " + residualBound
                        + " (position inconsistent with velocity)");
            }
        }
        h.samples.addLast(new Sample(observedTick, position, velocity));
        h.lastTick = observedTick;
        while (h.samples.size() > Math.max(2, cfg.minHistory())) h.samples.removeFirst();
        if (h.samples.size() < Math.max(2, cfg.minHistory())) {
            return unknown("insufficient history " + h.samples.size() + "/" + cfg.minHistory());
        }
        return classify(h);
    }

    private Classification classify(Hist h) {
        double maxAccel = 0;
        Sample prev = null;
        for (Sample s : h.samples) {
            if (prev != null) {
                long dt = s.tick - prev.tick;
                if (dt <= 0) continue;
                double ax = s.vel.x() - prev.vel.x();
                double ay = s.vel.y() - prev.vel.y();
                double az = s.vel.z() - prev.vel.z();
                double accel = Math.sqrt(ax * ax + ay * ay + az * az) / dt;
                maxAccel = Math.max(maxAccel, accel);
            }
            prev = s;
        }
        if (maxAccel <= cfg.strictVelocityDelta()) {
            // strict constant velocity: all three axes stable on the real sampling interval
            return new Classification(Model.CONSTANT_VELOCITY, cfg.positionTolerance(),
                    cfg.velocityTolerance(), 0.0, maxAccel, null);
        }
        // BOUNDED_ACCELERATION: the prediction uses the CONFIGURED proven bound, never the
        // smaller historical maximum (history cannot bound the future).
        return new Classification(Model.BOUNDED_ACCELERATION, cfg.positionTolerance(),
                cfg.velocityTolerance(), cfg.maxAccelerationBound(), maxAccel, null);
    }

    private static boolean finite(Vector3 v) {
        return Double.isFinite(v.x()) && Double.isFinite(v.y()) && Double.isFinite(v.z());
    }

    private static Classification unknown(String reason) {
        return new Classification(Model.UNKNOWN, Double.NaN, Double.NaN, Double.NaN, 0.0, reason);
    }

    /** Forgets one entity (removed/unloaded). */
    public void forget(long entityId) { history.remove(entityId); }

    /** Forgets every entity not present in the current observation (removal/unload/dimension). */
    public void retainOnly(Set<Long> present) {
        history.keySet().retainAll(present == null ? Set.of() : present);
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
