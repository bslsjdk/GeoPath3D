package io.geopath3d.path;

import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.movement.MotionPrimitive;
import io.geopath3d.validation.ValidationResult;

import java.util.ArrayList;
import java.util.List;

/**
 * Immutable planned path. Always retains the exact user-provided start and goal as first/last
 * waypoints. validationStatus records whether a PathValidator accepted it; only VALID paths
 * may be delivered as executable.
 */
public final class Path {
    public enum ValidationStatus { UNVALIDATED, VALID, INVALID }

    private final List<Vector3> waypoints;
    private final List<PathSegment> segments;
    private final double totalLength;
    private final MovementProfile movementProfile;
    private final long environmentRevision;
    private final ValidationStatus validationStatus;
    private final List<String> validationFailures;

    private Path(List<Vector3> waypoints, List<PathSegment> segments, MovementProfile profile, long revision,
                 ValidationStatus status, List<String> failures) {
        if (waypoints == null || waypoints.isEmpty()) throw new IllegalArgumentException("waypoints required");
        if (profile == null) throw new IllegalArgumentException("movementProfile required");
        if (status == null) throw new IllegalArgumentException("status required");
        this.waypoints = List.copyOf(waypoints);
        this.segments = List.copyOf(segments);
        this.movementProfile = profile;
        this.environmentRevision = revision;
        this.validationStatus = status;
        this.validationFailures = failures == null ? List.of() : List.copyOf(failures);
        double len = 0;
        for (PathSegment s : segments) len += s.length();
        this.totalLength = len;
    }

    /** Builds a path from waypoints, creating straight translation segments. */
    public static Path of(List<Vector3> waypoints, MovementProfile profile, long environmentRevision) {
        List<Vector3> pts = List.copyOf(waypoints);
        List<PathSegment> segs = new ArrayList<>(Math.max(0, pts.size() - 1));
        for (int i = 1; i < pts.size(); i++) segs.add(PathSegment.translate(pts.get(i - 1), pts.get(i)));
        return new Path(pts, segs, profile, environmentRevision, ValidationStatus.UNVALIDATED, List.of());
    }

    /** Builds a path from explicit segments, deriving waypoints from segment endpoints. */
    public static Path fromSegments(List<PathSegment> segments, MovementProfile profile, long environmentRevision) {
        if (segments == null || segments.isEmpty()) throw new IllegalArgumentException("segments required");
        List<Vector3> pts = new ArrayList<>(segments.size() + 1);
        pts.add(segments.get(0).start());
        for (PathSegment s : segments) pts.add(s.end());
        return new Path(pts, segments, profile, environmentRevision, ValidationStatus.UNVALIDATED, List.of());
    }

    /** Builds a path from explicit waypoints AND segments (segments may carry actions). */
    public static Path ofWithSegments(List<Vector3> waypoints, List<PathSegment> segments,
                                      MovementProfile profile, long environmentRevision) {
        if (waypoints == null || waypoints.isEmpty()) throw new IllegalArgumentException("waypoints required");
        if (segments == null || segments.isEmpty()) throw new IllegalArgumentException("segments required");
        return new Path(waypoints, segments, profile, environmentRevision, ValidationStatus.UNVALIDATED, List.of());
    }

    public List<Vector3> waypoints() { return waypoints; }
    public List<PathSegment> segments() { return segments; }
    public double totalLength() { return totalLength; }
    public MovementProfile movementProfile() { return movementProfile; }
    public long environmentRevision() { return environmentRevision; }
    public ValidationStatus validationStatus() { return validationStatus; }
    public List<String> validationFailures() { return validationFailures; }
    public Vector3 start() { return waypoints.get(0); }
    public Vector3 goal() { return waypoints.get(waypoints.size() - 1); }

    public Path withValidation(ValidationResult result) {
        return new Path(waypoints, segments, movementProfile, environmentRevision,
                result.valid() ? ValidationStatus.VALID : ValidationStatus.INVALID, result.failures());
    }

    public Path withValidationStatus(ValidationStatus status, List<String> failures) {
        return new Path(waypoints, segments, movementProfile, environmentRevision, status, failures);
    }

    public Path withEnvironmentRevision(long revision) {
        return new Path(waypoints, segments, movementProfile, revision, validationStatus, validationFailures);
    }

    public List<MotionPrimitive> primitives() {
        List<MotionPrimitive> out = new ArrayList<>(segments.size());
        for (PathSegment s : segments) out.add(s.primitive());
        return out;
    }
}
