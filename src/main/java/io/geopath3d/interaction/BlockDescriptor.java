package io.geopath3d.interaction;

import java.util.Map;

/**
 * Opaque block/entity state descriptor supplied by mc-ai. GeoPath3D never interprets the id
 * or properties; they are echoed in verification expectations for mc-ai to check.
 */
public record BlockDescriptor(String id, Map<String, String> properties) {
    public BlockDescriptor {
        if (id == null || id.isBlank()) throw new IllegalArgumentException("id required");
        if (properties == null) properties = Map.of();
        else {
            for (Map.Entry<String, String> e : properties.entrySet()) {
                if (e.getKey() == null || e.getKey().isBlank() || e.getValue() == null)
                    throw new IllegalArgumentException("properties must have non-blank keys and non-null values");
            }
            properties = Map.copyOf(properties);
        }
    }

    public BlockDescriptor(String id) { this(id, Map.of()); }

    /** Stable textual description used as expected state in verification. */
    public String describe() {
        if (properties.isEmpty()) return id;
        StringBuilder sb = new StringBuilder(id).append('[');
        boolean first = true;
        for (Map.Entry<String, String> e : new java.util.TreeMap<>(properties).entrySet()) {
            if (!first) sb.append(',');
            sb.append(e.getKey()).append('=').append(e.getValue());
            first = false;
        }
        return sb.append(']').toString();
    }
}
