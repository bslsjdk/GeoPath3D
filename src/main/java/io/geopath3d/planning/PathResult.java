package io.geopath3d.planning;

import io.geopath3d.path.Path;

import java.util.List;

/**
 * Unified planner result. Only SUCCESS carries a validated Path in path(); partialPath is a
 * search by-product and must never be treated as a validated executable path.
 */
public final class PathResult {
    private final PathStatus status;
    private final Path path;
    private final Path partialPath;
    private final SearchStatistics statistics;
    private final long environmentRevision;
    private final List<String> diagnostics;
    private final String terminationReason;
    private final boolean solutionValidated;
    private final boolean searchCompleted;
    private final boolean optimalityProven;

    private PathResult(PathStatus status, Path path, Path partialPath, SearchStatistics statistics,
                       long environmentRevision, List<String> diagnostics) {
        this(status, path, partialPath, statistics, environmentRevision, diagnostics,
             null, status == PathStatus.SUCCESS, status == PathStatus.SUCCESS || status == PathStatus.NO_PATH,
             status == PathStatus.SUCCESS);
    }

    private PathResult(PathStatus status, Path path, Path partialPath, SearchStatistics statistics,
                       long environmentRevision, List<String> diagnostics, String terminationReason,
                       boolean solutionValidated, boolean searchCompleted, boolean optimalityProven) {
        this.status = status;
        this.path = path;
        this.partialPath = partialPath;
        this.statistics = statistics;
        this.environmentRevision = environmentRevision;
        this.diagnostics = diagnostics == null ? List.of() : List.copyOf(diagnostics);
        this.terminationReason = terminationReason;
        this.solutionValidated = solutionValidated;
        this.searchCompleted = searchCompleted;
        this.optimalityProven = optimalityProven;
    }

    public static PathResult success(Path path, SearchStatistics stats, long revision, List<String> diagnostics) {
        return new PathResult(PathStatus.SUCCESS, path, null, stats, revision, diagnostics);
    }

    /** A fully validated path found before the search completed its optimality proof. */
    public static PathResult partial(Path path, SearchStatistics stats, long revision, String reason, List<String> diagnostics) {
        if (path == null || path.validationStatus() != io.geopath3d.path.Path.ValidationStatus.VALID) {
            throw new IllegalArgumentException("PARTIAL requires a fully validated path");
        }
        return new PathResult(PathStatus.PARTIAL, path, null, stats, revision, diagnostics,
                reason, true, false, false);
    }

    public static PathResult failure(PathStatus status, Path partialPath, SearchStatistics stats, long revision, List<String> diagnostics) {
        if (status == PathStatus.SUCCESS) throw new IllegalArgumentException("use success() for SUCCESS");
        return new PathResult(status, null, partialPath, stats, revision, diagnostics);
    }

    public PathStatus status() { return status; }
    public Path path() { return path; }
    public Path partialPath() { return partialPath; }
    public SearchStatistics statistics() { return statistics; }
    public long environmentRevision() { return environmentRevision; }
    public List<String> diagnostics() { return diagnostics; }
    public boolean success() { return status == PathStatus.SUCCESS || status == PathStatus.PARTIAL; }
    public String terminationReason() { return terminationReason; }
    public boolean solutionValidated() { return solutionValidated; }
    public boolean searchCompleted() { return searchCompleted; }
    public boolean optimalityProven() { return optimalityProven; }
}
