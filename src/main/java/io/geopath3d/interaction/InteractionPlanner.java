package io.geopath3d.interaction;

import io.geopath3d.api.BlockPos;
import io.geopath3d.api.goal.Direction;
import io.geopath3d.api.goal.GoalContext;
import io.geopath3d.api.goal.GoalResolution;
import io.geopath3d.api.goal.GoalResolver;
import io.geopath3d.api.goal.GoalSpec;
import io.geopath3d.api.goal.ResolvedGoal;
import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.collision.ContinuousCollisionDetector;
import io.geopath3d.collision.CollisionDetector;
import io.geopath3d.environment.CollisionObject;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.environment.EnvironmentSnapshot;
import io.geopath3d.geometry.AABB;
import io.geopath3d.math.Transform3D;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.EntityObservation;
import io.geopath3d.view.LineOfSight;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Pure spatial interaction planning (contract §16 / task §8): computes standable positions,
 * aim orientation, reach/line-of-sight checks, preconditions and structured verification for
 * place/break/container/entity interactions. It never executes an operation and never decides
 * Minecraft block/item semantics; mc-ai executes and verifies the real game state.
 */
public final class InteractionPlanner {
    private static final int MAX_STANDS = 8;

    private final ContactPolicy policy;

    public InteractionPlanner() { this(ContactPolicy.ALLOW_TOUCHING); }

    public InteractionPlanner(ContactPolicy policy) {
        if (policy == null) throw new IllegalArgumentException("policy required");
        this.policy = policy;
    }

    public PlacePlan planPlace(PlaceRequest req, GoalContext ctx) {
        if (req == null || ctx == null) throw new IllegalArgumentException("request and context required");
        BlockPos clicked = new BlockPos(req.targetX(), req.targetY(), req.targetZ());
        BlockPos target = clicked.add(req.face().dx(), req.face().dy(), req.face().dz());
        if (!inWorldBounds(ctx.snapshot(), target))
            return new PlacePlan(InteractionStatus.UNLOADED, List.of(), null, List.of(),
                    List.of("target cell " + target + " is outside the loaded world bounds"));
        if (cellHasCollision(ctx.snapshot(), target))
            return new PlacePlan(InteractionStatus.BLOCKED, List.of(), null, List.of(),
                    List.of("target cell " + target + " is not replaceable (occupied)"));
        if (!cellHasCollision(ctx.snapshot(), clicked))
            return new PlacePlan(InteractionStatus.BLOCKED, List.of(), null, List.of(),
                    List.of("clicked block " + clicked + " has no collision shape to place against"));
        List<InteractionStand> stands = faceStands(ctx, clicked, req.face());
        if (stands.isEmpty())
            return new PlacePlan(InteractionStatus.UNREACHABLE, List.of(), null, List.of(),
                    List.of("no standable position with line of sight to placement face"));
        Verification verification = Verification.blockChanged(target, req.block().describe(), req.timeoutTicks());
        return new PlacePlan(InteractionStatus.OK, stands, verification,
                List.of("target_cell_replaceable", "supporting_block_present", "stand_with_line_of_sight"),
                List.of());
    }

    public BreakPlan planBreak(BreakRequest req, GoalContext ctx) {
        if (req == null || ctx == null) throw new IllegalArgumentException("request and context required");
        BlockPos target = new BlockPos(req.x(), req.y(), req.z());
        if (!inWorldBounds(ctx.snapshot(), target))
            return new BreakPlan(InteractionStatus.UNLOADED, List.of(), null, null, List.of(),
                    List.of("target block " + target + " is outside the loaded world bounds"));
        if (!cellHasCollision(ctx.snapshot(), target))
            return new BreakPlan(InteractionStatus.BLOCKED, List.of(), null, null, List.of(),
                    List.of("no block with collision shape at " + target));
        List<InteractionStand> stands = allFaceStands(ctx, target);
        if (stands.isEmpty())
            return new BreakPlan(InteractionStatus.UNREACHABLE, List.of(), null, null, List.of(),
                    List.of("no standable position with line of sight to target block " + target));
        Verification verification = Verification.blockChanged(target, req.expectedStateAfter(), req.timeoutTicks());
        return new BreakPlan(InteractionStatus.OK, stands, null, verification,
                List.of("block_present", "stand_with_line_of_sight"), List.of());
    }

    public ContainerPlan planContainer(ContainerRequest req, GoalContext ctx) {
        if (req == null || ctx == null) throw new IllegalArgumentException("request and context required");
        BlockPos target = new BlockPos(req.x(), req.y(), req.z());
        if (!inWorldBounds(ctx.snapshot(), target))
            return new ContainerPlan(InteractionStatus.UNLOADED, List.of(), req.container(), null, List.of(),
                    List.of("container block " + target + " is outside the loaded world bounds"));
        if (!cellHasCollision(ctx.snapshot(), target))
            return new ContainerPlan(InteractionStatus.BLOCKED, List.of(), req.container(), null, List.of(),
                    List.of("no container block with collision shape at " + target));
        List<InteractionStand> stands = allFaceStands(ctx, target);
        if (stands.isEmpty())
            return new ContainerPlan(InteractionStatus.UNREACHABLE, List.of(), req.container(), null, List.of(),
                    List.of("no standable position with line of sight to container " + target));
        Verification verification = Verification.screenOpened(target, req.container().describe(),
                req.expectedScreen(), req.timeoutTicks());
        return new ContainerPlan(InteractionStatus.OK, stands, req.container(), verification,
                List.of("container_present", "stand_with_line_of_sight"), List.of());
    }

    public EntityInteractPlan planEntityInteract(EntityRequest req, GoalContext ctx) {
        if (req == null || ctx == null) throw new IllegalArgumentException("request and context required");
        EntityObservation obs = ctx.entities().get(req.entityId());
        if (obs == null)
            return new EntityInteractPlan(InteractionStatus.UNKNOWN, List.of(), req.entityId(), null, List.of(),
                    List.of("entity " + req.entityId() + " is not observed"));
        if (obs.isExpiredAt(ctx.nowTick()))
            return new EntityInteractPlan(InteractionStatus.UNKNOWN, List.of(), req.entityId(), null, List.of(),
                    List.of("entity " + req.entityId() + " observation expired at tick " + ctx.nowTick()));
        Vector3 pos = obs.predict(ctx.nowTick()).transformAt(ctx.nowTick()).translation();
        AABB box = obs.shape().worldBounds(Transform3D.translation(pos));
        double half = Math.max(box.sizeX(), box.sizeZ()) / 2.0;
        double distance = Math.max(1.0, half + 0.6);
        if (distance > ctx.interactionReach())
            return new EntityInteractPlan(InteractionStatus.UNREACHABLE, List.of(), req.entityId(), null, List.of(),
                    List.of("safe interaction distance " + distance + " exceeds reach " + ctx.interactionReach()));
        GoalResolution res = new GoalResolver(policy).resolve(new GoalSpec.EntityPosition(req.entityId(), distance), ctx);
        if (!res.resolved())
            return new EntityInteractPlan(InteractionStatus.UNREACHABLE, List.of(), req.entityId(), null, List.of(),
                    List.of("no standable position at interaction distance from entity " + req.entityId()));
        Vector3 lookTarget = new Vector3(pos.x(), pos.y() + 0.9, pos.z());
        CollisionWorld world = new CollisionWorld(ctx.snapshot(), new CollisionDetector(), policy);
        LineOfSight los = new LineOfSight(world, new ContinuousCollisionDetector(), policy, 0.02);
        List<InteractionStand> stands = new ArrayList<>();
        for (ResolvedGoal g : res.candidates()) {
            Vector3 eye = new Vector3(g.feetPosition().x(), g.feetPosition().y() + ctx.eyeHeight(), g.feetPosition().z());
            double eyeDist = eye.distance(lookTarget);
            if (eyeDist > ctx.interactionReach() + 1e-9) continue;
            if (!los.visible(eye, lookTarget)) continue;
            stands.add(new InteractionStand(g.feetPosition(), g.yawDegrees(), g.pitchDegrees(), eyeDist,
                    g.horizontalTolerance(), g.verticalTolerance()));
        }
        stands = limit(stands);
        if (stands.isEmpty())
            return new EntityInteractPlan(InteractionStatus.UNREACHABLE, List.of(), req.entityId(), null, List.of(),
                    List.of("no standable position with line of sight to entity " + req.entityId()));
        Verification verification = Verification.entityInteracted(req.expectedState(), req.timeoutTicks());
        return new EntityInteractPlan(InteractionStatus.OK, stands, req.entityId(), verification,
                List.of("entity_observed", "stand_with_line_of_sight"), List.of());
    }

    // ---- helpers ----

    private List<InteractionStand> faceStands(GoalContext ctx, BlockPos cell, Direction face) {
        GoalResolution res = new GoalResolver(policy).resolve(
                new GoalSpec.BlockFace(cell.x(), cell.y(), cell.z(), face, 0.5, 0.5), ctx);
        if (!res.resolved()) return List.of();
        Vector3 target = GoalResolver.facePoint(cell.x(), cell.y(), cell.z(), face, 0.5, 0.5);
        List<InteractionStand> out = new ArrayList<>();
        for (ResolvedGoal g : res.candidates()) {
            Vector3 eye = new Vector3(g.feetPosition().x(), g.feetPosition().y() + ctx.eyeHeight(), g.feetPosition().z());
            out.add(new InteractionStand(g.feetPosition(), g.yawDegrees(), g.pitchDegrees(),
                    eye.distance(target), g.horizontalTolerance(), g.verticalTolerance()));
        }
        return out;
    }

    private List<InteractionStand> allFaceStands(GoalContext ctx, BlockPos cell) {
        Map<String, InteractionStand> byFeet = new LinkedHashMap<>();
        for (Direction face : Direction.values()) {
            for (InteractionStand stand : faceStands(ctx, cell, face)) {
                String key = Math.round(stand.feetPosition().x() * 1000) + ":" + Math.round(stand.feetPosition().y() * 1000)
                        + ":" + Math.round(stand.feetPosition().z() * 1000);
                InteractionStand existing = byFeet.get(key);
                if (existing == null || stand.eyeDistance() < existing.eyeDistance()) byFeet.put(key, stand);
            }
        }
        List<InteractionStand> out = new ArrayList<>(byFeet.values());
        out.sort((a, b) -> {
            int c = Double.compare(a.eyeDistance(), b.eyeDistance());
            if (c != 0) return c;
            c = Double.compare(a.feetPosition().y(), b.feetPosition().y());
            if (c != 0) return c;
            return Double.compare(a.feetPosition().x(), b.feetPosition().x());
        });
        return limit(out);
    }

    private static List<InteractionStand> limit(List<InteractionStand> list) {
        return list.size() <= MAX_STANDS ? List.copyOf(list) : List.copyOf(list.subList(0, MAX_STANDS));
    }

    private static boolean inWorldBounds(EnvironmentSnapshot snapshot, BlockPos cell) {
        return snapshot.worldBounds().contains(new Vector3(cell.x() + 0.5, cell.y() + 0.5, cell.z() + 0.5));
    }

    private static boolean cellHasCollision(EnvironmentSnapshot snapshot, BlockPos cell) {
        AABB box = AABB.of(cell.x(), cell.y(), cell.z(), cell.x() + 1.0, cell.y() + 1.0, cell.z() + 1.0);
        for (CollisionObject o : snapshot.objects()) {
            if (o.worldBounds().intersectsOpen(box)) return true;
        }
        return false;
    }
}
