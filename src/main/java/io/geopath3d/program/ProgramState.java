package io.geopath3d.program;

import io.geopath3d.api.BlockPos;
import io.geopath3d.math.Vector3;

import java.util.Map;

/**
 * Standardized state supplied by mc-ai for pure condition evaluation and program inspection.
 * Missing blocks/entities are absent from the maps; evaluators never invent values.
 */
public record ProgramState(Vector3 playerPosition, Vector3 velocity, boolean onGround,
                           long tick, int iterationCount, Map<BlockPos, String> blocks,
                           Map<Long, Vector3> entityPositions, Map<String, String> variables) {
    public ProgramState {
        if (playerPosition == null || velocity == null)
            throw new IllegalArgumentException("playerPosition and velocity required");
        if (tick < 0) throw new IllegalArgumentException("tick must be >= 0");
        if (iterationCount < 0) throw new IllegalArgumentException("iterationCount must be >= 0");
        blocks = copy(blocks, "blocks");
        entityPositions = copy(entityPositions, "entityPositions");
        variables = copy(variables, "variables");
    }

    private static <K, V> Map<K, V> copy(Map<K, V> source, String field) {
        if (source == null) return Map.of();
        for (Map.Entry<K, V> e : source.entrySet()) {
            if (e.getKey() == null || e.getValue() == null)
                throw new IllegalArgumentException(field + " must not contain null keys/values");
        }
        return Map.copyOf(source);
    }

    public static ProgramState of(Vector3 playerPosition, boolean onGround, long tick) {
        return new ProgramState(playerPosition, Vector3.ZERO, onGround, tick, 0,
                Map.of(), Map.of(), Map.of());
    }

    public ProgramState withIterationCount(int count) {
        return new ProgramState(playerPosition, velocity, onGround, tick, count, blocks, entityPositions, variables);
    }

    public ProgramState withBlocks(Map<BlockPos, String> value) {
        return new ProgramState(playerPosition, velocity, onGround, tick, iterationCount, value, entityPositions, variables);
    }

    public ProgramState withEntities(Map<Long, Vector3> value) {
        return new ProgramState(playerPosition, velocity, onGround, tick, iterationCount, blocks, value, variables);
    }

    public ProgramState withVariables(Map<String, String> value) {
        return new ProgramState(playerPosition, velocity, onGround, tick, iterationCount, blocks, entityPositions, value);
    }
}
