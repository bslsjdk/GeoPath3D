package io.geopath3d.api.goal;

import io.geopath3d.api.MovementMode;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.collision.CollisionDetector;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.view.LineOfSight;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * Resolves precise spatial goals into concrete standable feet positions (contract §11 / task §7.2).
 *
 * <p>Every candidate is checked against the real collision shapes and ground support: the player
 * AABB must not collide with the world and must have support under the feet. For face/surface
 * targets the expected yaw/pitch is computed from the eye position to the target point and the
 * line of sight must be unobstructed. Unknown/blocked/unloaded targets are refused explicitly.
 */
public final class GoalResolver {
    public static final double DEFAULT_HORIZONTAL_TOLERANCE = 0.1;
    public static final double DEFAULT_VERTICAL_TOLERANCE = 0.05;
    public static final double GEOMETRIC_HORIZONTAL_TOLERANCE = 0.5;
    public static final double GEOMETRIC_VERTICAL_TOLERANCE = 0.05;
    private static final int MAX_CANDIDATES = 8;
    private static final int RING_ANGLES = 24;

    private final ContactPolicy policy;

    public GoalResolver() { this(ContactPolicy.ALLOW_TOUCHING); }

    public GoalResolver(ContactPolicy policy) {
        if (policy == null) throw new IllegalArgumentException("policy required");
        this.policy = policy;
    }

    public GoalResolution resolve(GoalSpec spec, GoalContext ctx) {
        if (spec == null || ctx == null) throw new IllegalArgumentException("spec and context required");
        if (!ctx.player().groundNavigationEligible()) {
            return result(GoalResolution.Status.UNSUPPORTED, spec.type(), List.of(), Set.of(),
                    List.of("player state is not eligible for ground navigation"));
        }
        World w = new World(ctx);
        return switch (spec) {
            case GoalSpec.WorldPosition s -> resolveWorldPosition(w, s);
            case GoalSpec.BlockCenter s -> resolveExact(w, s.type(),
                    new Vector3(s.x() + 0.5, s.y() + 1.0, s.z() + 0.5), s.yaw(), null,
                    DEFAULT_HORIZONTAL_TOLERANCE, DEFAULT_VERTICAL_TOLERANCE);
            case GoalSpec.BlockCorner s -> resolveCorner(w, s);
            case GoalSpec.BlockEdge s -> resolveEdge(w, s);
            case GoalSpec.BlockFace s -> resolveFace(w, s.type(), s.x(), s.y(), s.z(), s.face(), s.u(), s.v(), null);
            case GoalSpec.SurfacePoint s -> resolveFace(w, s.type(), s.x(), s.y(), s.z(), s.face(), s.u(), s.v(), null);
            case GoalSpec.RelativePosition s -> resolveRelative(w, s);
            case GoalSpec.EntityPosition s -> resolveEntity(w, s);
            case GoalSpec.RegionGoal s -> resolveRegion(w, s);
            case GoalSpec.CustomGeometry s -> resolveCustom(w, s);
        };
    }

    // ---- goal kinds ----

    private GoalResolution resolveWorldPosition(World w, GoalSpec.WorldPosition s) {
        return resolveExact(w, s.type(), s.feet(), s.yaw(), s.pitch(), s.tolerance(), DEFAULT_VERTICAL_TOLERANCE);
    }

    private GoalResolution resolveExact(World w, GoalType type, Vector3 feet, Float yaw, Float pitch,
                                        double tolH, double tolV) {
        if (!w.inWorldBounds(feet)) {
            return result(GoalResolution.Status.UNLOADED, type, List.of(), Set.of(),
                    List.of("target is outside the loaded world bounds"));
        }
        if (w.collides(feet)) {
            return result(GoalResolution.Status.GOAL_BLOCKED, type, List.of(), Set.of(),
                    List.of("target feet position collides with world geometry"));
        }
        if (!w.supported(feet)) {
            return result(GoalResolution.Status.UNREACHABLE, type, List.of(), Set.of(),
                    List.of("no ground support at target feet position"));
        }
        ResolvedGoal rg = new ResolvedGoal(feet, yaw == null ? Float.NaN : yaw,
                pitch == null ? Float.NaN : pitch, tolH, tolV);
        return result(GoalResolution.Status.RESOLVED, type, List.of(rg), modesFor(rg), List.of());
    }

    private GoalResolution resolveCorner(World w, GoalSpec.BlockCorner s) {
        double cx = s.x() + ((s.corner() & 1) != 0 ? 1.0 : 0.0);
        double cy = s.y() + ((s.corner() & 2) != 0 ? 1.0 : 0.0);
        double cz = s.z() + ((s.corner() & 4) != 0 ? 1.0 : 0.0);
        Vector3 corner = new Vector3(cx, cy, cz);
        List<ResolvedGoal> candidates = searchNear(w, corner, GEOMETRIC_HORIZONTAL_TOLERANCE, s.yaw());
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.GOAL_BLOCKED, s.type(), List.of(), Set.of(),
                    List.of("no standable position near block corner " + corner));
        }
        return result(GoalResolution.Status.RESOLVED, s.type(), candidates,
                modesFor(candidates.get(0)), List.of());
    }

    private GoalResolution resolveEdge(World w, GoalSpec.BlockEdge s) {
        Vector3 a;
        Vector3 b;
        int f = s.fixedBits();
        if (s.axis() == 0) { // edge along X, fixed y/z
            double y = s.y() + ((f & 1) != 0 ? 1.0 : 0.0);
            double z = s.z() + ((f & 2) != 0 ? 1.0 : 0.0);
            a = new Vector3(s.x(), y, z);
            b = new Vector3(s.x() + 1.0, y, z);
        } else if (s.axis() == 1) { // edge along Y, fixed x/z
            double x = s.x() + ((f & 1) != 0 ? 1.0 : 0.0);
            double z = s.z() + ((f & 2) != 0 ? 1.0 : 0.0);
            a = new Vector3(x, s.y(), z);
            b = new Vector3(x, s.y() + 1.0, z);
        } else { // edge along Z, fixed x/y
            double x = s.x() + ((f & 1) != 0 ? 1.0 : 0.0);
            double y = s.y() + ((f & 2) != 0 ? 1.0 : 0.0);
            a = new Vector3(x, y, s.z());
            b = new Vector3(x, y, s.z() + 1.0);
        }
        List<ResolvedGoal> candidates = new ArrayList<>();
        int samples = 5;
        for (int i = 0; i < samples; i++) {
            double t = samples == 1 ? 0.5 : i / (double) (samples - 1);
            Vector3 p = a.lerp(b, t);
            for (ResolvedGoal rg : searchNear(w, p, GEOMETRIC_HORIZONTAL_TOLERANCE, s.yaw())) {
                addCandidate(candidates, rg);
            }
        }
        sortByPlayerDistance(candidates, w.ctx.player().feet());
        candidates = limit(candidates);
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.GOAL_BLOCKED, s.type(), List.of(), Set.of(),
                    List.of("no standable position along block edge"));
        }
        return result(GoalResolution.Status.RESOLVED, s.type(), candidates,
                modesFor(candidates.get(0)), List.of());
    }

    private GoalResolution resolveFace(World w, GoalType type, int bx, int by, int bz,
                                       Direction face, double u, double v, Float explicitYaw) {
        Vector3 target = facePoint(bx, by, bz, face, u, v);
        if (!w.inWorldBounds(target)) {
            return result(GoalResolution.Status.UNLOADED, type, List.of(), Set.of(),
                    List.of("target surface point is outside the loaded world bounds"));
        }
        double reach = w.ctx.interactionReach();
        List<ResolvedGoal> candidates = new ArrayList<>();
        int baseY = (int) Math.floor(target.y());
        int[] ys = {baseY, baseY - 1, baseY + 1};
        for (int y : ys) {
            for (double r = 0.6; r <= reach + 1e-9; r += 0.35) {
                for (int k = 0; k < RING_ANGLES; k++) {
                    double ang = 2.0 * Math.PI * k / RING_ANGLES;
                    Vector3 feet = new Vector3(target.x() + Math.cos(ang) * r, y, target.z() + Math.sin(ang) * r);
                    if (!w.standable(feet)) continue;
                    Vector3 eye = new Vector3(feet.x(), feet.y() + w.ctx.eyeHeight(), feet.z());
                    double horiz = Math.hypot(target.x() - eye.x(), target.z() - eye.z());
                    if (horiz < 0.25) continue;
                    if (eye.distance(target) > reach + 1e-9) continue;
                    if (!w.visibleToFace(eye, target)) continue;
                    float yaw = explicitYaw != null ? explicitYaw : yawTo(eye, target);
                    float pitch = pitchTo(eye, target);
                    if (Float.isNaN(yaw) || Float.isNaN(pitch)) continue;
                    ResolvedGoal rg = new ResolvedGoal(feet, yaw, pitch,
                            GEOMETRIC_HORIZONTAL_TOLERANCE, GEOMETRIC_VERTICAL_TOLERANCE);
                    addCandidate(candidates, rg);
                }
            }
        }
        sortByEyeDistance(candidates, target, w.ctx.eyeHeight());
        candidates = limit(candidates);
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.GOAL_BLOCKED, type, List.of(), Set.of(),
                    List.of("no standable position with line of sight to target point " + target));
        }
        return result(GoalResolution.Status.RESOLVED, type, candidates,
                modesFor(candidates.get(0)), List.of());
    }

    private GoalResolution resolveRelative(World w, GoalSpec.RelativePosition s) {
        Vector3 base = w.ctx.player().feet();
        double wx;
        double wy;
        double wz;
        if (s.localToYaw()) {
            double yawRad = Math.toRadians(w.ctx.playerYawDegrees());
            // forward = (-sin(yaw), cos(yaw)), right = (-cos(yaw), -sin(yaw))
            double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
            double rx = -Math.cos(yawRad), rz = -Math.sin(yawRad);
            wx = base.x() + fx * s.dz() + rx * s.dx();
            wy = base.y() + s.dy();
            wz = base.z() + fz * s.dz() + rz * s.dx();
        } else {
            wx = base.x() + s.dx();
            wy = base.y() + s.dy();
            wz = base.z() + s.dz();
        }
        return resolveExact(w, s.type(), new Vector3(wx, wy, wz), s.yaw(), null,
                DEFAULT_HORIZONTAL_TOLERANCE, DEFAULT_VERTICAL_TOLERANCE);
    }

    private GoalResolution resolveEntity(World w, GoalSpec.EntityPosition s) {
        EntityObservation obs = w.ctx.entities().get(s.entityId());
        if (obs == null) {
            return result(GoalResolution.Status.UNKNOWN_ENTITY, s.type(), List.of(), Set.of(),
                    List.of("entity " + s.entityId() + " is not observed"));
        }
        if (obs.isExpiredAt(w.ctx.nowTick())) {
            return result(GoalResolution.Status.UNKNOWN_ENTITY, s.type(), List.of(), Set.of(),
                    List.of("entity " + s.entityId() + " observation expired at tick " + w.ctx.nowTick()));
        }
        Vector3 pos = obs.predict(w.ctx.nowTick()).transformAt(w.ctx.nowTick()).translation();
        Vector3 lookTarget = new Vector3(pos.x(), pos.y() + 0.9, pos.z());
        List<ResolvedGoal> candidates = new ArrayList<>();
        for (int k = 0; k < RING_ANGLES; k++) {
            double ang = 2.0 * Math.PI * k / RING_ANGLES;
            Vector3 feet = new Vector3(pos.x() + Math.cos(ang) * s.safeDistance(), pos.y(),
                    pos.z() + Math.sin(ang) * s.safeDistance());
            if (!w.standable(feet)) continue;
            Vector3 eye = new Vector3(feet.x(), feet.y() + w.ctx.eyeHeight(), feet.z());
            float yaw = s.yaw() != null ? s.yaw() : yawTo(eye, lookTarget);
            float pitch = pitchTo(eye, lookTarget);
            if (Float.isNaN(yaw) || Float.isNaN(pitch)) continue;
            ResolvedGoal rg = new ResolvedGoal(feet, yaw, pitch,
                    GEOMETRIC_HORIZONTAL_TOLERANCE, GEOMETRIC_VERTICAL_TOLERANCE);
            addCandidate(candidates, rg);
        }
        sortByPlayerDistance(candidates, w.ctx.player().feet());
        candidates = limit(candidates);
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.UNREACHABLE, s.type(), List.of(), Set.of(),
                    List.of("no standable position at safe distance " + s.safeDistance()
                            + " from entity " + s.entityId()));
        }
        return result(GoalResolution.Status.RESOLVED, s.type(), candidates,
                modesFor(candidates.get(0)), List.of());
    }

    private GoalResolution resolveRegion(World w, GoalSpec.RegionGoal s) {
        AABB r = s.region();
        double area = Math.max(1e-9, r.sizeX() * r.sizeZ());
        double stepXZ = Math.max(0.25, Math.sqrt(area / 2000.0));
        double height = Math.max(1e-9, r.sizeY());
        double stepY = Math.max(0.25, Math.sqrt(height / 16.0));
        List<ResolvedGoal> candidates = new ArrayList<>();
        for (double x = r.minX(); x <= r.maxX() + 1e-9; x += stepXZ) {
            for (double z = r.minZ(); z <= r.maxZ() + 1e-9; z += stepXZ) {
                for (double y = r.minY(); y <= r.maxY() + 1e-9; y += stepY) {
                    Vector3 feet = new Vector3(x, y, z);
                    if (!w.standable(feet)) continue;
                    ResolvedGoal rg = new ResolvedGoal(feet, s.yaw() == null ? Float.NaN : s.yaw(),
                            Float.NaN, GEOMETRIC_HORIZONTAL_TOLERANCE, GEOMETRIC_VERTICAL_TOLERANCE);
                    addCandidate(candidates, rg);
                    if (candidates.size() >= 64) break;
                }
                if (candidates.size() >= 64) break;
            }
            if (candidates.size() >= 64) break;
        }
        sortByPlayerDistance(candidates, w.ctx.player().feet());
        candidates = limit(candidates);
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.GOAL_BLOCKED, s.type(), List.of(), Set.of(),
                    List.of("no standable position inside region " + r));
        }
        return result(GoalResolution.Status.RESOLVED, s.type(), candidates,
                modesFor(candidates.get(0)), List.of());
    }

    private GoalResolution resolveCustom(World w, GoalSpec.CustomGeometry s) {
        List<ResolvedGoal> candidates = new ArrayList<>();
        for (Vector3 p : s.points()) {
            for (ResolvedGoal rg : searchNear(w, p, GEOMETRIC_HORIZONTAL_TOLERANCE, s.yaw())) {
                addCandidate(candidates, rg);
            }
        }
        sortByPlayerDistance(candidates, w.ctx.player().feet());
        candidates = limit(candidates);
        if (candidates.isEmpty()) {
            return result(GoalResolution.Status.GOAL_BLOCKED, s.type(), List.of(), Set.of(),
                    List.of("no standable position near custom geometry points"));
        }
        return result(GoalResolution.Status.RESOLVED, s.type(), candidates,
                modesFor(candidates.get(0)), List.of());
    }

    // ---- candidate search ----

    private List<ResolvedGoal> searchNear(World w, Vector3 target, double tolH, Float explicitYaw) {
        double radius = Math.max(tolH, 0.25);
        double step = radius <= 0.3 ? 0.05 : 0.1;
        int n = (int) Math.ceil(radius / step);
        List<ResolvedGoal> out = new ArrayList<>();
        for (int ix = -n; ix <= n; ix++) {
            for (int iz = -n; iz <= n; iz++) {
                double dx = ix * step;
                double dz = iz * step;
                if (dx * dx + dz * dz > radius * radius + 1e-9) continue;
                if (Math.abs(dx) > tolH + 1e-9 || Math.abs(dz) > tolH + 1e-9) continue;
                Vector3 feet = new Vector3(target.x() + dx, target.y(), target.z() + dz);
                if (!w.standable(feet)) continue;
                float yaw = explicitYaw == null ? Float.NaN : explicitYaw;
                ResolvedGoal rg = new ResolvedGoal(feet, yaw, Float.NaN, tolH, GEOMETRIC_VERTICAL_TOLERANCE);
                addCandidate(out, rg);
            }
        }
        sortByPlayerDistance(out, w.ctx.player().feet());
        return out;
    }

    private static void addCandidate(List<ResolvedGoal> list, ResolvedGoal candidate) {
        for (ResolvedGoal existing : list) {
            if (existing.feetPosition().distanceSquared(candidate.feetPosition()) < 0.02 * 0.02
                    && sameOrientation(existing, candidate)) return;
        }
        list.add(candidate);
    }

    private static boolean sameOrientation(ResolvedGoal a, ResolvedGoal b) {
        boolean ay = Float.isNaN(a.yawDegrees()), by = Float.isNaN(b.yawDegrees());
        if (ay != by) return false;
        if (!ay && Math.abs(a.yawDegrees() - b.yawDegrees()) > 1e-3) return false;
        boolean ap = Float.isNaN(a.pitchDegrees()), bp = Float.isNaN(b.pitchDegrees());
        if (ap != bp) return false;
        return ap || Math.abs(a.pitchDegrees() - b.pitchDegrees()) <= 1e-3;
    }

    private static void sortByPlayerDistance(List<ResolvedGoal> list, Vector3 playerFeet) {
        list.sort((a, b) -> {
            int c = Double.compare(a.feetPosition().distanceSquared(playerFeet),
                    b.feetPosition().distanceSquared(playerFeet));
            if (c != 0) return c;
            c = Double.compare(a.feetPosition().y(), b.feetPosition().y());
            if (c != 0) return c;
            return Double.compare(a.feetPosition().x(), b.feetPosition().x());
        });
    }

    private static void sortByEyeDistance(List<ResolvedGoal> list, Vector3 target, double eyeHeight) {
        list.sort((a, b) -> {
            double da = a.feetPosition().add(0, eyeHeight, 0).distanceSquared(target);
            double db = b.feetPosition().add(0, eyeHeight, 0).distanceSquared(target);
            int c = Double.compare(da, db);
            if (c != 0) return c;
            c = Double.compare(a.feetPosition().y(), b.feetPosition().y());
            if (c != 0) return c;
            return Double.compare(a.feetPosition().x(), b.feetPosition().x());
        });
    }

    private static List<ResolvedGoal> limit(List<ResolvedGoal> list) {
        return list.size() <= MAX_CANDIDATES ? List.copyOf(list) : List.copyOf(list.subList(0, MAX_CANDIDATES));
    }

    // ---- geometry helpers ----

    private static Vector3 facePoint(int bx, int by, int bz, Direction face, double u, double v) {
        return switch (face) {
            case UP -> new Vector3(bx + u, by + 1.0, bz + v);
            case DOWN -> new Vector3(bx + u, by, bz + v);
            case NORTH -> new Vector3(bx + u, by + v, bz);
            case SOUTH -> new Vector3(bx + u, by + v, bz + 1.0);
            case WEST -> new Vector3(bx, by + v, bz + u);
            case EAST -> new Vector3(bx + 1.0, by + v, bz + u);
        };
    }

    /** Minecraft yaw convention: 0 = +Z, clockwise positive (90 = -X). */
    public static float yawTo(Vector3 eye, Vector3 target) {
        double dx = target.x() - eye.x();
        double dz = target.z() - eye.z();
        if (Math.hypot(dx, dz) < 1e-9) return Float.NaN;
        return (float) Math.toDegrees(Math.atan2(-dx, dz));
    }

    /** Minecraft pitch convention: 0 = horizontal, positive = looking down. */
    public static float pitchTo(Vector3 eye, Vector3 target) {
        double dx = target.x() - eye.x();
        double dy = target.y() - eye.y();
        double dz = target.z() - eye.z();
        double horizontal = Math.hypot(dx, dz);
        if (horizontal < 1e-9 && Math.abs(dy) < 1e-9) return Float.NaN;
        return (float) -Math.toDegrees(Math.atan2(dy, horizontal));
    }

    private static Set<MovementMode> modesFor(ResolvedGoal rg) {
        EnumSet<MovementMode> modes = EnumSet.of(MovementMode.WALK);
        if (rg.hasOrientation()) modes.add(MovementMode.LOOK_AT);
        return modes;
    }

    private static GoalResolution result(GoalResolution.Status status, GoalType type,
                                         List<ResolvedGoal> candidates, Set<MovementMode> modes,
                                         List<String> diagnostics) {
        return new GoalResolution(status, type, candidates, modes, diagnostics);
    }

    /** Snapshot-backed collision/support/LOS queries for one resolution call. */
    private final class World {
        final GoalContext ctx;
        final CollisionWorld world;
        final SupportModel support;
        final LineOfSight los;
        final Shape3D shape;
        final double halfWidth;
        final double height;

        World(GoalContext ctx) {
            this.ctx = ctx;
            EnvironmentSnapshot snapshot = ctx.snapshot();
            this.world = new CollisionWorld(snapshot, new CollisionDetector(), policy);
            this.support = new SupportModel(world, policy);
            this.los = new LineOfSight(world, new ContinuousCollisionDetector(), policy, 0.02);
            this.shape = ctx.profile().collisionShape();
            this.halfWidth = ctx.player().width() / 2.0;
            this.height = ctx.player().height();
        }

        AABB playerBox(Vector3 feet) {
            return AABB.of(feet.x() - halfWidth, feet.y(), feet.z() - halfWidth,
                    feet.x() + halfWidth, feet.y() + height, feet.z() + halfWidth);
        }

        boolean inWorldBounds(Vector3 feet) {
            return ctx.snapshot().worldBounds().contains(playerBox(feet));
        }

        boolean collides(Vector3 feet) {
            return world.isColliding(shape, Transform3D.translation(feet));
        }

        boolean supported(Vector3 feet) {
            return support.isSupported(ctx.profile(), feet);
        }

        boolean standable(Vector3 feet) {
            if (!inWorldBounds(feet)) return false;
            if (collides(feet)) return false;
            return supported(feet);
        }

        /**
         * Line of sight to a point on a block face. The segment is shortened by a few
         * centimetres before the target so the target block's own collision shape (touched at
         * the face) is not mistaken for an occluder by the finite-size LOS sensor.
         */
        boolean visibleToFace(Vector3 eye, Vector3 target) {
            Vector3 back = eye.subtract(target);
            double len = back.length();
            if (len <= 1e-9) return false;
            double shorten = Math.min(0.05, len * 0.5);
            Vector3 before = target.add(back.scale(shorten / len));
            return los.visible(eye, before);
        }
    }
}
