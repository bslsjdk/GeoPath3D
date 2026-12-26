package io.geopath3d.program;

import io.geopath3d.api.BlockPos;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Vector3;

import java.util.List;

/**
 * Pure condition evaluated against a {@link ProgramState} supplied by mc-ai (contract §15).
 * No condition reads the game directly; unknown data evaluates to false (never guessed).
 */
public sealed interface Condition permits Condition.PositionInRegion, Condition.DistanceTo,
        Condition.OnGround, Condition.VelocityBelow, Condition.BlockAt, Condition.EntityNear,
        Condition.TickAtLeast, Condition.IterationAtLeast, Condition.VariableEquals,
        Condition.And, Condition.Or, Condition.Not {

    record PositionInRegion(AABB region) implements Condition {
        public PositionInRegion { if (region == null) throw new IllegalArgumentException("region required"); }
    }

    record DistanceTo(Vector3 point, double maxDistance) implements Condition {
        public DistanceTo {
            if (point == null) throw new IllegalArgumentException("point required");
            if (!(maxDistance >= 0) || !Double.isFinite(maxDistance))
                throw new IllegalArgumentException("maxDistance must be finite and >= 0");
        }
    }

    record OnGround() implements Condition {}

    record VelocityBelow(double maxSpeed) implements Condition {
        public VelocityBelow {
            if (!(maxSpeed >= 0) || !Double.isFinite(maxSpeed))
                throw new IllegalArgumentException("maxSpeed must be finite and >= 0");
        }
    }

    record BlockAt(BlockPos pos, String expectedDescriptor) implements Condition {
        public BlockAt {
            if (pos == null) throw new IllegalArgumentException("pos required");
            if (expectedDescriptor == null || expectedDescriptor.isBlank())
                throw new IllegalArgumentException("expectedDescriptor required");
        }
    }

    record EntityNear(long entityId, double maxDistance) implements Condition {
        public EntityNear {
            if (!(maxDistance >= 0) || !Double.isFinite(maxDistance))
                throw new IllegalArgumentException("maxDistance must be finite and >= 0");
        }
    }

    record TickAtLeast(long tick) implements Condition {
        public TickAtLeast { if (tick < 0) throw new IllegalArgumentException("tick must be >= 0"); }
    }

    record IterationAtLeast(int count) implements Condition {
        public IterationAtLeast { if (count < 0) throw new IllegalArgumentException("count must be >= 0"); }
    }

    record VariableEquals(String name, String value) implements Condition {
        public VariableEquals {
            if (name == null || name.isBlank()) throw new IllegalArgumentException("name required");
            if (value == null) throw new IllegalArgumentException("value required");
        }
    }

    record And(List<Condition> terms) implements Condition {
        public And {
            if (terms == null || terms.isEmpty()) throw new IllegalArgumentException("terms required");
            for (Condition c : terms) if (c == null) throw new IllegalArgumentException("terms must not contain null");
            terms = List.copyOf(terms);
        }
    }

    record Or(List<Condition> terms) implements Condition {
        public Or {
            if (terms == null || terms.isEmpty()) throw new IllegalArgumentException("terms required");
            for (Condition c : terms) if (c == null) throw new IllegalArgumentException("terms must not contain null");
            terms = List.copyOf(terms);
        }
    }

    record Not(Condition term) implements Condition {
        public Not { if (term == null) throw new IllegalArgumentException("term required"); }
    }
}
