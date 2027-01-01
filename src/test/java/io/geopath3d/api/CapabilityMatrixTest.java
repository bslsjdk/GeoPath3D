package io.geopath3d.api;

import io.geopath3d.action.MotionParameters;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.MovementProfile;
import io.geopath3d.planning.GridSpec;
import io.geopath3d.planning.SearchAlgorithm;
import io.geopath3d.runtime.MinecraftPlayerProfiles;
import io.geopath3d.runtime.PlayerState;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Explicit capability discovery: supported/unverified/unsupported rows and request-mode split. */
class CapabilityMatrixTest {
    private static EnvironmentSnapshot flat() {
        List<CollisionObject> objs = new ArrayList<>();
        objs.add(new CollisionObject(1, new BoxShape(AABB.of(-2, -1, -2, 8, 0, 2)), Transform3D.IDENTITY));
        return new EnvironmentSnapshot(1, objs, AABB.of(-8, -4, -8, 8, 16, 8));
    }

    private static PlannerRequest request(GeoPath3D api, MovementMode mode) {
        EnvironmentSnapshot env = flat();
        MovementProfile profile = MinecraftPlayerProfiles.standing(MotionParameters.minecraftDefaults());
        PlannerRequestBuilder b = api.request().start(new Vector3(0.5, 0, 0.5))
                .goal(new Vector3(4.5, 0, 0.5)).profile(profile).environment(env)
                .grid(GridSpec.uniform(Vector3.ZERO, 0.5, env.worldBounds()))
                .algorithm(SearchAlgorithm.ASTAR).mode(mode);
        return b.build();
    }

    @Test
    void engineMatrixMatchesCapabilitiesAndDeclaresUnsupportedReasons() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        CapabilityMatrix matrix = api.capabilityMatrix();
        assertEquals(CapabilityMatrix.engine(), matrix);
        Capabilities caps = api.capabilities();

        Set<String> supportedIds = new HashSet<>();
        for (CapabilityEntry e : matrix.entries()) {
            assertFalse(e.id().isBlank());
            if (e.status() != CapabilityStatus.SUPPORTED) assertFalse(e.reason().isBlank(), e.id());
            if (e.id().startsWith(CapabilityMatrix.MOVEMENT_PREFIX) && e.status() == CapabilityStatus.SUPPORTED)
                supportedIds.add(e.id());
        }
        Set<String> expectedIds = new HashSet<>();
        for (MovementMode m : caps.supportedMovementModes()) expectedIds.add(CapabilityMatrix.movementId(m));
        assertEquals(expectedIds, supportedIds, "matrix supported movements must equal Capabilities");

        for (MovementMode m : MovementMode.values()) {
            boolean supported = matrix.movement(m).isPresent()
                    && matrix.movement(m).get().status() == CapabilityStatus.SUPPORTED;
            assertEquals(caps.supportsMovementMode(m), supported, "matrix/capabilities mismatch for " + m);
        }
        for (MovementMode m : List.of(MovementMode.SWIM, MovementMode.CLIMB)) {
            CapabilityEntry e = matrix.movement(m).orElseThrow();
            assertEquals(CapabilityStatus.UNSUPPORTED, e.status());
            assertFalse(e.reason().isBlank());
            assertFalse(caps.supportsMovementMode(m));
            assertFalse(CapabilityMatrix.engine().requestModeSupported(m));
        }
        for (String id : List.of(CapabilityMatrix.VEHICLE_BOAT, CapabilityMatrix.VEHICLE_MINECART,
                CapabilityMatrix.VEHICLE_HORSE, "movement.fly", "movement.lava")) {
            CapabilityEntry e = matrix.entry(id).orElseThrow();
            assertEquals(CapabilityStatus.UNSUPPORTED, e.status(), id);
            assertFalse(e.reason().isBlank(), id);
        }
        // Request modes are only WALK/SPRINT/SNEAK; action/execution primitives are supported
        // capabilities but must not be mistaken for PlannerRequestBuilder.mode values.
        Set<MovementMode> requestModes = Set.of(MovementMode.WALK, MovementMode.SPRINT, MovementMode.SNEAK);
        for (MovementMode m : MovementMode.values()) {
            assertEquals(requestModes.contains(m), caps.supportsRequestMode(m), "request mode " + m);
            assertEquals(requestModes.contains(m), matrix.requestModeSupported(m), "matrix request " + m);
        }
        assertFalse(matrix.requestModeSupported(null));
        assertTrue(matrix.entry("does.not.exist").isEmpty());
        assertTrue(matrix.status("does.not.exist").isEmpty());
        assertTrue(matrix.entry(null).isEmpty());
        // entries are deterministic/sorted and immutable
        List<String> ids = matrix.entries().stream().map(CapabilityEntry::id).toList();
        List<String> sorted = new ArrayList<>(ids);
        java.util.Collections.sort(sorted);
        assertEquals(sorted, ids);
        assertThrows(UnsupportedOperationException.class, () -> matrix.entries().add(
                new CapabilityEntry("x", CapabilityStatus.UNSUPPORTED, "r")));
    }

    @Test
    void unverifiedAndUnsupportedRowsAreDistinctAndValidated() {
        CapabilityEntry unverified = new CapabilityEntry("movement.example", CapabilityStatus.UNVERIFIED,
                "engine code pending real-client probe");
        CapabilityEntry unsupported = new CapabilityEntry("vehicle.example", CapabilityStatus.UNSUPPORTED,
                "no engine model");
        CapabilityEntry supported = new CapabilityEntry("movement.walk", CapabilityStatus.SUPPORTED, "");
        CapabilityMatrix custom = new CapabilityMatrix(List.of(unsupported, unverified, supported));
        assertEquals(List.of(unverified), custom.unverified());
        assertEquals(List.of(unsupported), custom.unsupported());
        assertEquals(CapabilityStatus.UNVERIFIED, custom.status("movement.example").orElseThrow());
        assertEquals(CapabilityStatus.UNSUPPORTED, custom.status("vehicle.example").orElseThrow());
        assertEquals(CapabilityStatus.SUPPORTED, custom.status("movement.walk").orElseThrow());
        assertTrue(custom.requestModeSupported(MovementMode.WALK));
        assertFalse(custom.requestModeSupported(MovementMode.SWIM));

        assertThrows(IllegalArgumentException.class,
                () -> new CapabilityEntry("x", CapabilityStatus.UNSUPPORTED, " "));
        assertThrows(IllegalArgumentException.class,
                () -> new CapabilityEntry("x", CapabilityStatus.UNVERIFIED, ""));
        assertThrows(IllegalArgumentException.class, () -> new CapabilityEntry("", CapabilityStatus.SUPPORTED, ""));
        assertThrows(IllegalArgumentException.class, () -> new CapabilityEntry("x", null, "r"));
        assertThrows(IllegalArgumentException.class, () -> new CapabilityMatrix(null));
        assertThrows(IllegalArgumentException.class, () -> new CapabilityMatrix(java.util.Arrays.asList(
                new CapabilityEntry("a", CapabilityStatus.SUPPORTED, ""), null)));
        assertThrows(IllegalArgumentException.class, () -> new CapabilityMatrix(List.of(
                new CapabilityEntry("a", CapabilityStatus.SUPPORTED, ""),
                new CapabilityEntry("a", CapabilityStatus.UNSUPPORTED, "dup"))));
    }

    @Test
    void nonRequestModesAreRejectedExplicitlyAtBuild() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        for (MovementMode m : MovementMode.values()) {
            if (m == MovementMode.WALK || m == MovementMode.SPRINT || m == MovementMode.SNEAK) continue;
            IllegalArgumentException ex = assertThrows(IllegalArgumentException.class,
                    () -> request(api, m), "mode " + m + " must not be accepted as request mode");
            assertNotNull(ex.getMessage());
            assertTrue(ex.getMessage().contains("unsupported request movement mode"), ex.getMessage());
        }
    }

    @Test
    void requestModesProducePlansOnlyWhenDeclaredSupported() {
        GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
        for (MovementMode m : List.of(MovementMode.WALK, MovementMode.SPRINT, MovementMode.SNEAK)) {
            assertTrue(api.capabilities().supportsRequestMode(m));
            PlannerRequest req = request(api, m);
            assertEquals(m, req.mode());
            assertEquals(m, req.withGoal(new Vector3(2.5, 0, 0.5)).mode());
        }
    }
}
