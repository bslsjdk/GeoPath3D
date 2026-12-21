package io.geopath3d.replan;

import io.geopath3d.path.Path;

import java.util.List;

/** Outcome of a replan attempt. Only SUCCESS carries a fully validated path. */
public final class ReplanResult {
    public enum Status {
        SUCCESS,            // new path fully validated
        ALREADY_VALID,      // old path still valid, no replan needed
        FULL_REPLAN,        // local repair failed, full replan succeeded
        NO_PATH,            // no path exists in new environment
        INVALID_INPUT
    }

    private final Status status;
    private final Path path;
    private final int preservedPrefixSegments;
    private final long oldRevision, newRevision;
    private final List<String> diagnostics;

    private ReplanResult(Status s, Path p, int prefix, long oldRev, long newRev, List<String> d) {
        this.status = s; this.path = p; this.preservedPrefixSegments = prefix;
        this.oldRevision = oldRev; this.newRevision = newRev;
        this.diagnostics = d == null ? List.of() : List.copyOf(d);
    }

    public static ReplanResult alreadyValid(Path p, long rev) {
        // Phase-8 fix: geometry may still be valid after a revision bump, but the returned path
        // must carry the CURRENT revision, otherwise a default validate() rejects it immediately.
        Path synced = p.environmentRevision() == rev ? p : p.withEnvironmentRevision(rev);
        return new ReplanResult(Status.ALREADY_VALID, synced, p.segments().size(), p.environmentRevision(), rev,
                List.of("path still valid geometrically; revision synced"));
    }
    public static ReplanResult success(Path p, int prefix, long oldRev, long newRev, List<String> d) {
        return new ReplanResult(Status.SUCCESS, p, prefix, oldRev, newRev, d);
    }
    public static ReplanResult fullReplan(Path p, long oldRev, long newRev, List<String> d) {
        return new ReplanResult(Status.FULL_REPLAN, p, 0, oldRev, newRev, d);
    }
    public static ReplanResult noPath(long oldRev, long newRev, List<String> d) {
        return new ReplanResult(Status.NO_PATH, null, 0, oldRev, newRev, d);
    }

    public Status status() { return status; }
    public Path path() { return path; }
    public int preservedPrefixSegments() { return preservedPrefixSegments; }
    public long oldRevision() { return oldRevision; }
    public long newRevision() { return newRevision; }
    public List<String> diagnostics() { return diagnostics; }
    public boolean success() { return status == Status.SUCCESS || status == Status.FULL_REPLAN || status == Status.ALREADY_VALID; }
}
