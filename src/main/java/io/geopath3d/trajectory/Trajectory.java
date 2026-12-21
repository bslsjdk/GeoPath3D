package io.geopath3d.trajectory;

import io.geopath3d.path.Path;

import java.util.List;

/** A time-parameterised trajectory derived from a geometric Path. */
public final class Trajectory {
    private final List<TrajectoryPoint> points;
    private final double duration;
    private final Path sourcePath;
    private final boolean validated;
    private final String fallbackReason;

    private Trajectory(List<TrajectoryPoint> points, double duration, Path sourcePath,
                       boolean validated, String fallbackReason) {
        this.points = List.copyOf(points);
        this.duration = duration;
        this.sourcePath = sourcePath;
        this.validated = validated;
        this.fallbackReason = fallbackReason;
    }

    public static Trajectory of(List<TrajectoryPoint> points, Path source, boolean validated, String reason) {
        double d = points.isEmpty() ? 0 : points.get(points.size() - 1).time();
        return new Trajectory(points, d, source, validated, reason);
    }

    public List<TrajectoryPoint> points() { return points; }
    public double duration() { return duration; }
    public Path sourcePath() { return sourcePath; }
    public boolean validated() { return validated; }
    public String fallbackReason() { return fallbackReason; }
    public int size() { return points.size(); }
}
