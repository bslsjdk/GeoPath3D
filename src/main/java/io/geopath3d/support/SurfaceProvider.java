package io.geopath3d.support;

import io.geopath3d.environment.EnvironmentSnapshot;

import java.util.List;

/** Extracts support surfaces from an environment snapshot. Game-specific adapters implement this. */
@FunctionalInterface
public interface SurfaceProvider {
    List<SupportSurface> surfaces(EnvironmentSnapshot snapshot);
}
