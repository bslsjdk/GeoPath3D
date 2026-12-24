package io.geopath3d.runtime;

import io.geopath3d.action.Action;
import io.geopath3d.path.Path;
import io.geopath3d.path.PathSegment;

import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-27 P0-1: a timed execution schedule alongside the geometric {@link Path}.
 *
 * The planner proves safety against ABSOLUTE ticks; this record is the contract that carries
 * that schedule into execution so a proven WAIT is actually executed instead of being dropped
 * during path reconstruction. Every step is one executable segment (a real action macro,
 * including WAIT) with its start tick and duration on the same tick axis as the observations.
 *
 * Invariants (checked in the constructor):
 *  - planStartTick >= 0; steps are contiguous: step[0].startTick == planStartTick,
 *    step[i].startTick == step[i-1].startTick + step[i-1].ticks;
 *  - arrivalTick == planStartTick + sum(step.ticks);
 *  - segments.size() == steps.size() and each segment's action is the step's action;
 *  - dynamicRevision is the revision of the observations the plan was validated against.
 */
public record TimedPath(Path path, long planStartTick, long arrivalTick, long dynamicRevision,
                        List<Step> steps) {
    public record Step(long startTick, int ticks, PathSegment segment, boolean waitStep) {
        public Step {
            if (segment == null) throw new IllegalArgumentException("segment required");
            if (ticks <= 0) throw new IllegalArgumentException("ticks must be > 0");
            if (waitStep != (segment.action() != null
                    && segment.action().kind() == io.geopath3d.action.ActionKind.WAIT))
                throw new IllegalArgumentException("wait flag must match the segment action kind");
        }
        public Action action() { return segment.action(); }
        public long endTick() { return startTick + ticks; }
    }

    public TimedPath {
        if (path == null) throw new IllegalArgumentException("path required");
        if (planStartTick < 0) throw new IllegalArgumentException("planStartTick must be >= 0");
        if (steps == null) throw new IllegalArgumentException("steps required");
        steps = List.copyOf(steps);
        if (steps.size() != path.segments().size())
            throw new IllegalArgumentException("timed path must have one step per path segment");
        long t = planStartTick;
        for (int i = 0; i < steps.size(); i++) {
            Step s = steps.get(i);
            if (s.startTick() != t)
                throw new IllegalArgumentException("non-contiguous step " + i + ": start " + s.startTick() + " != " + t);
            PathSegment ps = path.segments().get(i);
            if (s.segment() != ps)
                throw new IllegalArgumentException("step " + i + " segment must be the path's segment");
            t += s.ticks();
        }
        if (t != arrivalTick)
            throw new IllegalArgumentException("arrivalTick " + arrivalTick + " != end of schedule " + t);
    }

    public static TimedPath of(Path path, long planStartTick, long arrivalTick, long dynamicRevision) {
        List<Step> steps = new ArrayList<>();
        long t = planStartTick;
        for (PathSegment seg : path.segments()) {
            Action a = seg.action();
            if (a == null) throw new IllegalArgumentException("every timed path segment must carry an action");
            boolean wait = a.kind() == io.geopath3d.action.ActionKind.WAIT;
            steps.add(new Step(t, a.ticks(), seg, wait));
            t += a.ticks();
        }
        return new TimedPath(path, planStartTick, arrivalTick, dynamicRevision, steps);
    }

    public int waitTicks() {
        int n = 0;
        for (Step s : steps) if (s.waitStep()) n += s.ticks();
        return n;
    }
    public boolean hasWait() { return waitTicks() > 0; }

    /** Tick at which the given step index starts. */
    public long stepStartTick(int index) { return steps.get(index).startTick(); }

    /**
     * Maps an absolute planned tick to the step index currently executing, or -1 if the tick
     * is outside the schedule. Used by the executor to detect a missed schedule.
     */
    public int stepIndexAt(long tick) {
        for (int i = 0; i < steps.size(); i++) {
            Step s = steps.get(i);
            if (tick >= s.startTick() && tick < s.endTick()) return i;
        }
        return -1;
    }
}
