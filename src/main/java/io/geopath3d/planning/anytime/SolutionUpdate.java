package io.geopath3d.planning.anytime;

import io.geopath3d.path.Path;
import io.geopath3d.planning.PathResult;

/** Immutable snapshot of an anytime solution update. Never exposes internal mutable state. */
public record SolutionUpdate(
        Path path,
        double cost,
        boolean first,
        boolean improved,
        PathResult originalResult) {
    public SolutionUpdate {
        if (path == null || originalResult == null) throw new IllegalArgumentException("arguments required");
    }
}
