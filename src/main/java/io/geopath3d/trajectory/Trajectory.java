package io.geopath3d.trajectory;

import io.geopath3d.path.Path;

import java.util.ArrayList;
import java.util.List;

/**
 * A time-parameterised trajectory derived from a geometric Path (PHASE-11).
 * Carries EXPLICIT motion segments so generator, validator and CCD share one interpretation.
 * duration() = last point time - first point time (absolute time base preserved).
 */
public final class Trajectory {
    private final List<TrajectoryPoint> points;
    private final List<TrajectorySegment> segments;
    private final double duration;
    private final double startTime;
    private final Path sourcePath;
    private final boolean validated;
    private final String fallbackReason;

    private Trajectory(List<TrajectoryPoint> points, List<TrajectorySegment> segments, double duration,
                       double startTime, Path sourcePath, boolean validated, String fallbackReason) {
        this.points = List.copyOf(points);
        this.segments = segments == null ? List.of() : List.copyOf(segments);
        this.duration = duration;
        this.startTime = startTime;
        this.sourcePath = sourcePath;
        this.validated = validated;
        this.fallbackReason = fallbackReason;
    }

    /** Legacy factory (point-only). Segments are inferred as constant-velocity for compatibility. */
    public static Trajectory of(List<TrajectoryPoint> points, Path source, boolean validated, String reason) {
        List<TrajectorySegment> segs = new ArrayList<>();
        for (int i = 0; i + 1 < points.size(); i++) {
            TrajectoryPoint a = points.get(i), b = points.get(i + 1);
            double dt = b.time() - a.time();
            if (dt > 1e-12) segs.add(TrajectorySegment.constantVelocity(a.position(), b.position().subtract(a.position()).scale(1/dt), a.time(), dt));
            // dt<=0 (duplicate timestamp) -> skip the segment; validator will reject non-increasing time.
        }
        double first = points.isEmpty() ? 0 : points.get(0).time();
        double last = points.isEmpty() ? 0 : points.get(points.size() - 1).time();
        return new Trajectory(points, segs, last - first, first, source, validated, reason);
    }

    /** Preferred factory: explicit segments; points are the segment endpoints (GROUNDED default). */
    public static Trajectory ofSegments(List<TrajectorySegment> segments, Path source, boolean validated, String reason) {
        return ofSegments(segments, source, validated, reason, null);
    }

    /**
     * Factory with explicit per-point motion states. states[i] corresponds to segment i's start
     * point; the last entry (if present) is the final endpoint. null state -> GROUNDED fallback is
     * NOT applied silently: callers must supply a state for every point or use the 4-arg factory.
     */
    public static Trajectory ofSegments(List<TrajectorySegment> segments, Path source, boolean validated,
                                        String reason, List<io.geopath3d.motion.MotionState> states) {
        int supportedCount = 0;
        for (TrajectorySegment s : segments) if (s.supported()) supportedCount++;
        int expected = supportedCount == 0 ? 0 : supportedCount + 1; // starts + final endpoint
        if (states != null && states.size() != expected)
            throw new IllegalArgumentException("states size " + states.size() + " != expected " + expected);
        List<TrajectoryPoint> pts = new ArrayList<>();
        int idx = 0;
        for (TrajectorySegment s : segments) {
            if (!s.supported()) continue;
            io.geopath3d.motion.MotionState st = states != null && idx < states.size()
                    ? states.get(idx) : io.geopath3d.motion.MotionState.GROUNDED;
            pts.add(new TrajectoryPoint(s.p0(), s.v0(), s.t0(), st,
                    s.v0().length() > 1e-9 ? Math.atan2(s.v0().z(), s.v0().x()) : 0));
            idx++;
        }
        if (!segments.isEmpty()) {
            TrajectorySegment last = segments.get(segments.size() - 1);
            io.geopath3d.motion.MotionState st = states != null && idx < states.size()
                    ? states.get(idx) : io.geopath3d.motion.MotionState.GROUNDED;
            pts.add(new TrajectoryPoint(last.p1(), last.v1(), last.t1(), st,
                    last.v1().length() > 1e-9 ? Math.atan2(last.v1().z(), last.v1().x()) : 0));
        }
        double first = segments.isEmpty() ? 0 : segments.get(0).t0();
        double end = segments.isEmpty() ? 0 : segments.get(segments.size() - 1).t1();
        return new Trajectory(pts, segments, end - first, first, source, validated, reason);
    }

    public List<TrajectoryPoint> points() { return points; }
    public List<TrajectorySegment> segments() { return segments; }
    public boolean hasExplicitSegments() { return !segments.isEmpty(); }
    public double duration() { return duration; }
    public double startTime() { return startTime; }
    public double endTime() { return startTime + duration; }
    public Path sourcePath() { return sourcePath; }
    public boolean validated() { return validated; }
    public String fallbackReason() { return fallbackReason; }
    public int size() { return points.size(); }
}
