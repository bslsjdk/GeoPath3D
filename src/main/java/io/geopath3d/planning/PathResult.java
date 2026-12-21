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

    private PathResult(PathStatus status, Path path, Path partialPath, SearchStatistics statistics,
                       long environmentRevision, List<String> diagnostics) {
        this.status = status;
        this.path = path;
        this.partialPath = partialPath;
        this.statistics = statistics;
        this.environmentRevision = environmentRevision;
        this.diagnostics = diagnostics == null ? List.of() : List.copyOf(diagnostics);
    }

    public static PathResult success(Path path, SearchStatistics stats, long revision, List<String> diagnostics) {
        return new PathResult(PathStatus.SUCCESS, path, null, stats, revision, diagnostics);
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
    public boolean success() { return status == PathStatus.SUCCESS; }
}
