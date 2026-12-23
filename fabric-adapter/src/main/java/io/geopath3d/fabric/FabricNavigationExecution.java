package io.geopath3d.fabric;

import io.geopath3d.math.Vector3;
import io.geopath3d.path.Path;
import io.geopath3d.runtime.ChunkCoverage;
import io.geopath3d.runtime.ChunkKey;
import io.geopath3d.runtime.NavigationExecutionController;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.runtime.RegionVersion;
import io.geopath3d.runtime.WorldStateSource;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

/**
 * PHASE-19: Fabric binding for the Minecraft-free {@link NavigationExecutionController}.
 *
 * Client thread only. Per tick it:
 *  1. captures the REAL player state (feet, box, onGround, water/fly/swim/vehicle);
 *  2. checks the live world identity, dimension, region version and chunk coverage;
 *  3. checks front collision risk and ground support using the live world + player ShapeContext;
 *  4. feeds all of that to the controller and applies the returned intent through
 *     {@link PlayerInputAdapter} (normal vanilla movement, no coordinate writes);
 *  5. releases the input on every non-RUNNING state (arrival, stale, failed, stopped, pause).
 *
 * The controller is pure core code; this class only adapts live Minecraft facts into it.
 */
public final class FabricNavigationExecution {
    private final PlayerInputAdapter input = new PlayerInputAdapter();
    private final NavigationExecutionController controller = new NavigationExecutionController();
    private FabricWorldStateSource source;
    private ClientWorld world;
    private String dimension;
    private RegionVersion startVersion;
    private java.util.Set<ChunkKey> pathChunks = java.util.Set.of();
    private ChunkCoverage coverage;
    private long requestId;
    private boolean pausedNeedsRevalidate;
    private String lastStatus = "idle";
    private int ticks;

    public NavigationExecutionController.State state() { return controller.state(); }
    public String status() { return lastStatus; }
    public int currentWaypointIndex() { return controller.currentWaypointIndex(); }
    public Vector3 currentWaypoint() { return controller.currentWaypoint(); }
    public NavigationExecutionController controller() { return controller; }
    public int ticks() { return ticks; }

    public boolean isActive() { return controller.isActive(); }

    /**
     * Client thread: starts execution of a validated path accepted for the current world.
     * Returns false (and releases input) if any safety precondition fails.
     */
    public boolean start(ClientPlayerEntity player, Path path, long requestId,
                         FabricWorldStateSource source, RegionVersion regionVersion,
                         ChunkCoverage coverage, long snapshotRevision) {
        if (player == null || path == null || source == null || regionVersion == null || coverage == null)
            throw new IllegalArgumentException("player, path, source, version and coverage required");
        release();
        if (path.validationStatus() != Path.ValidationStatus.VALID) {
            lastStatus = "rejected: path not validated";
            return false;
        }
        if (!regionVersion.reliable()) {
            lastStatus = "rejected: region version unreliable";
            return false;
        }
        if (path.environmentRevision() != snapshotRevision) {
            // The path was planned against a different snapshot content revision; do not start.
            lastStatus = "rejected: path revision mismatch";
            return false;
        }
        this.source = source;
        this.world = source.world();
        this.dimension = String.valueOf(world.getRegistryKey());
        this.coverage = coverage;
        this.pathChunks = pathChunks(path, regionVersion);
        // Scope the execution token to the path's chunks, matching the live per-tick check.
        // (The acceptance gate also compares only these chunks; a whole-region token would
        // never match the per-tick path-scoped capture and would stale on the first tick.)
        RegionVersion scoped = regionVersion.subset(pathChunks);
        this.startVersion = scoped;
        this.requestId = requestId;
        this.ticks = 0;
        this.pausedNeedsRevalidate = false;
        try {
            controller.start(new NavigationExecutionController.ExecutionHandle(requestId, path,
                    world, dimension, scoped, coverage));
            input.begin(player);
        } catch (RuntimeException e) {
            lastStatus = "rejected: " + e.getMessage();
            release();
            return false;
        }
        lastStatus = "started";
        return true;
    }

    /** Client thread: one control tick. Returns true while execution is active. */
    public boolean tick(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (controller.state() == NavigationExecutionController.State.IDLE
                || controller.state() == NavigationExecutionController.State.ARRIVED
                || controller.state() == NavigationExecutionController.State.FAILED
                || controller.state() == NavigationExecutionController.State.STALE
                || controller.state() == NavigationExecutionController.State.STOPPED) {
            input.release();
            return false;
        }
        if (player == null || currentWorld == null || currentWorld != world) {
            abort(NavigationExecutionController.State.STALE, "world gone or changed");
            return false;
        }
        ticks++;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        // live facts for the controller
        boolean frontBlocked = isFrontBlocked(player, currentWorld);
        boolean supported = hasGroundSupport(player, currentWorld);
        RegionVersion live = livePathVersion();
        boolean covOk = coverage.covers(ps.box());
        boolean manual = input.pollManualTakeover();
        // The change batch must cover the whole gap since the last accepted baseline
        // (the controller adopts a new baseline after an unrelated change).
        long since = controller.handle() == null ? startVersion.environmentVersion()
                : controller.handle().regionVersion().environmentVersion();
        var range = source.changesBetween(since);
        var vel = player.getVelocity();
        var out = controller.tick(new NavigationExecutionController.Input(ps, world, dimension,
                live, frontBlocked, supported, covOk, manual, System.nanoTime(),
                range.changes(), range.complete(), range, vel.x, vel.y, vel.z));
        lastStatus = out.note();
        if (out.state() == NavigationExecutionController.State.STALE) {
            String diff = liveDiff();
            if (diff != null && !diff.isEmpty()) lastStatus = lastStatus + " [" + diff + "]";
        }
        if (out.state() == NavigationExecutionController.State.RUNNING && !out.releaseInput()) {
            input.setYaw(player, out.yawDegrees());
            input.apply(out.forward(), out.sideways(), out.jump());
        } else {
            input.release();
            // PAUSED: the caller may revalidate and resume; other terminal states end here.
            if (out.state() != NavigationExecutionController.State.PAUSED) {
                // keep state for reporting; input already released
            }
        }
        return controller.isActive();
    }

    /** Client thread: pause and release input. */
    public void pause() {
        if (controller.state() == NavigationExecutionController.State.RUNNING) {
            controller.pause();
            input.release();
            pausedNeedsRevalidate = true;
            lastStatus = "paused";
        }
    }

    /** Client thread: revalidates against the live region version and resumes if still valid. */
    public boolean resume(ClientPlayerEntity player, ClientWorld currentWorld) {
        if (controller.state() != NavigationExecutionController.State.PAUSED) return false;
        if (player == null || currentWorld == null || currentWorld != world) {
            abort(NavigationExecutionController.State.STALE, "world changed before resume");
            return false;
        }
        RegionVersion live = livePathVersion();
        boolean covOk = coverage.covers(FabricPlayerStateAdapter.capture(player).box());
        try {
            controller.resume(live, covOk);
        } catch (RuntimeException e) {
            lastStatus = "resume rejected: " + e.getMessage();
            return false;
        }
        if (controller.state() == NavigationExecutionController.State.RUNNING) {
            input.begin(player);
            pausedNeedsRevalidate = false;
            lastStatus = "resumed";
            return true;
        }
        lastStatus = controller.note();
        return false;
    }

    public void abort(NavigationExecutionController.State target, String note) {
        controller.abort(target, note);
        input.release();
        lastStatus = note;
    }

    public void stop() {
        if (controller.state() != NavigationExecutionController.State.IDLE) {
            controller.stop();
        }
        input.release();
        lastStatus = "stopped";
    }

    /** Must be called on world change / disconnect / death: releases input immediately. */
    public void release() {
        input.release();
        if (controller.isActive()) controller.abort(NavigationExecutionController.State.STALE, "released");
    }

    public PlayerInputAdapter inputAdapter() { return input; }
    public long requestId() { return requestId; }
    public boolean pausedNeedsRevalidate() { return pausedNeedsRevalidate; }

    /**
     * Version token scoped to the chunks the path actually touches (not the whole request).
     * Captured from the LIVE source (chunk load state + current chunk version) at this tick.
     */
    private RegionVersion livePathVersion() {
        return RegionVersion.captureForChunks(source, world, dimension, pathChunks);
    }

    /**
     * Compare the live path-scoped token with the start token and return a human-readable diff
     * for diagnostics (chunk key, state/version before -> after), or null when they match.
     */
    public String liveDiff() {
        RegionVersion live = livePathVersion();
        if (startVersion.matches(live)) return null;
        StringBuilder sb = new StringBuilder();
        for (var e : startVersion.chunks().entrySet()) {
            var a = e.getValue();
            var b = live.chunks().get(e.getKey());
            if (b == null) { sb.append(e.getKey()).append(":missing "); continue; }
            if (a.state() != b.state() || a.version() != b.version() || a.lifecycle() != b.lifecycle())
                sb.append(e.getKey()).append(":").append(a.state()).append("/").append(a.version())
                        .append("->").append(b.state()).append("/").append(b.version()).append(" ");
        }
        return sb.toString();
    }

    /** Chunks intersecting the path polyline expanded by the player half-width + margin. */
    private static java.util.Set<ChunkKey> pathChunks(Path path, RegionVersion base) {
        java.util.Set<ChunkKey> keys = new java.util.LinkedHashSet<>();
        java.util.List<Vector3> pts = new java.util.ArrayList<>(path.waypoints());
        // PHASE-21: cover the full per-tick action trajectories (jump/fall arcs), not only the
        // waypoint polyline, so an unrelated change under the arc still stales the execution.
        for (io.geopath3d.path.PathSegment seg : path.segments()) {
            if (seg.hasAction()) pts.addAll(seg.action().trajectory().positions());
        }
        for (int i = 0; i + 1 < pts.size(); i++) {
            Vector3 a = pts.get(i), b = pts.get(i + 1);
            int x0 = (int) Math.floor(Math.min(a.x(), b.x()) - 1.0);
            int x1 = (int) Math.floor(Math.max(a.x(), b.x()) + 1.0);
            int z0 = (int) Math.floor(Math.min(a.z(), b.z()) - 1.0);
            int z1 = (int) Math.floor(Math.max(a.z(), b.z()) + 1.0);
            for (int cx = x0 >> 4; cx <= x1 >> 4; cx++)
                for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) keys.add(new ChunkKey(cx, cz));
        }
        // Keep only chunks the snapshot actually covered (a path must never rely on unknown ones).
        java.util.Set<ChunkKey> known = new java.util.LinkedHashSet<>();
        for (ChunkKey k : keys) if (base.chunks().containsKey(k)) known.add(k);
        return known;
    }

    /** Front collision check using the live world and the real player ShapeContext. */
    private boolean isFrontBlocked(ClientPlayerEntity player, ClientWorld w) {
        float yawRad = (float) Math.toRadians(player.getYaw());
        double fx = -Math.sin(yawRad), fz = Math.cos(yawRad);
        double step = 0.55; // player half-width + margin
        var box = player.getBoundingBox();
        double x = player.getX() + fx * step, z = player.getZ() + fz * step;
        var probe = box.offset(fx * step, 0, fz * step);
        // sample a few points in front: feet and head
        for (double y : new double[]{player.getY() + 0.1, player.getY() + 0.9, player.getY() + 1.6}) {
            BlockPos pos = new BlockPos((int) Math.floor(x), (int) Math.floor(y), (int) Math.floor(z));
            if (!w.isChunkLoaded(pos.getX() >> 4, pos.getZ() >> 4)) return true; // unknown is a risk
            var state = w.getBlockState(pos);
            var shape = state.getCollisionShape(w, pos, net.minecraft.block.ShapeContext.of(player));
            if (!shape.isEmpty()) {
                // PHASE-21: real collision sub-shapes, never the block's enclosing box.
                // getBoundingBox() of a stair/slab/fence would report a false block.
                if (intersectsAnySubBox(shape, pos, probe)) return true;
            }
        }
        return false;
    }
    /** True when any real collision sub-box of {@code shape} (offset by pos) intersects probe. */
    private static boolean intersectsAnySubBox(net.minecraft.util.shape.VoxelShape shape,
                                               BlockPos pos, net.minecraft.util.math.Box probe) {
        final boolean[] hit = {false};
        shape.forEachBox((minX, minY, minZ, maxX, maxY, maxZ) -> {
            var sub = new net.minecraft.util.math.Box(minX, minY, minZ, maxX, maxY, maxZ).offset(pos);
            if (sub.intersects(probe)) hit[0] = true;
        });
        return hit[0];
    }

    /**
     * Ground support check: a collision surface just below the player's feet.
     * PHASE-20: uses the real per-block collision shapes and the core SupportModel (sub-boxes
     * only), never the enclosing bounding box of a compound shape.
     */
    private boolean hasGroundSupport(ClientPlayerEntity player, ClientWorld w) {
        if (source == null || w != source.world()) return false;
        PlayerState ps = FabricPlayerStateAdapter.capture(player);
        if (!ps.groundNavigationEligible()) return false;
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        return io.geopath3d.runtime.LocalSupportQuery.isSupported(source, ps);
    }
}
