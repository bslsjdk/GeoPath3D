package io.geopath3d.fabric;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
import io.geopath3d.runtime.WorldChangeLog;
import io.geopath3d.runtime.WorldStateSource;
import net.minecraft.block.BlockState;
import net.minecraft.block.ShapeContext;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Box;
import net.minecraft.util.shape.VoxelShape;
import net.minecraft.world.chunk.ChunkStatus;
import net.minecraft.world.chunk.WorldChunk;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * PHASE-18/20: live ClientWorld -> GeoPath3D WorldStateSource.
 *
 * Thread rule: ALL methods that touch the ClientWorld MUST be called on the client thread.
 *
 * Version model (PHASE-20):
 *  - environmentVersion: monotonic world version, bumped exactly once per recorded change.
 *  - chunkVersion: bumped when a block in the chunk (or a neighbor-dependent shape affected by
 *    a change nearby) changes, and for chunk load/unload/refresh.
 *  - chunkLifecycleVersion: bumped on chunk load/unload/replacement and on a FULL chunk-data
 *    refresh (WorldChunk.loadFromPacket on an existing chunk), even when the content is equal.
 *  - change history: bounded records of affected block regions, each stamped with the world
 *    version it belongs to. A range (since, now] is only reported complete when the hooks are
 *    complete and no record in that range was evicted or lost.
 *
 * Reliability: reliableChunkVersions()/supportsChangeTracking() are true ONLY when every
 * required client hook was really installed (network handler mixin, ClientWorld mixin, chunk
 * lifecycle events and world-change event). A partial hook set is unreliable: callers must
 * refuse automatic navigation instead of trusting a version that could miss changes.
 */
public final class FabricWorldStateSource implements WorldStateSource {
    private final ClientWorld world;
    private final FabricWorldEventHooks.HookCapabilities capabilities;
    private static final Map<ClientWorld, FabricWorldStateSource> SOURCES =
            java.util.Collections.synchronizedMap(new java.util.WeakHashMap<>());
    public static FabricWorldStateSource forWorld(ClientWorld world) { return SOURCES.get(world); }

    private static final int MAX_CHANGE_HISTORY = 4096;
    private final WorldChangeLog changeLog;

    /** Real client path: reliability is derived from the hooks that actually got installed. */
    public FabricWorldStateSource(ClientWorld world) {
        this(world, FabricWorldEventHooks.capabilities());
    }

    public FabricWorldStateSource(ClientWorld world, FabricWorldEventHooks.HookCapabilities capabilities) {
        if (world == null) throw new IllegalArgumentException("world required");
        if (capabilities == null) throw new IllegalArgumentException("hook capabilities required");
        this.world = world;
        this.capabilities = capabilities;
        this.changeLog = new WorldChangeLog(MAX_CHANGE_HISTORY,
                world.getBottomY(), world.getBottomY() + world.getHeight() - 1);
        SOURCES.put(world, this);
    }

    /** Compatibility constructor: explicit reliability flag; the real client never uses this. */
    public FabricWorldStateSource(ClientWorld world, boolean hooksInstalled) {
        this(world, hooksInstalled ? FabricWorldEventHooks.HookCapabilities.allInstalled()
                : FabricWorldEventHooks.HookCapabilities.none());
    }

    public FabricWorldEventHooks.HookCapabilities hookCapabilities() { return capabilities; }

    /** PHASE-20: current change-history size (bounded) and truncation state. */
    public int changeHistorySize() { return changeLog.historySize(); }
    public boolean changeHistoryTruncated() { return changeLog.historyTruncated(); }

    /**
     * Records a real block change at (x,y,z). {@code neighborhood} is true when the change can
     * affect a neighbor-dependent collision shape (fence, wall, stairs, door, pane, ...): then the
     * affected region is the block plus its six face neighbors. One world version is assigned and
     * the affected chunk versions are bumped; the record is stamped with that same version so the
     * range (since, now] always contains it exactly once.
     */
    public void applyBlockChange(int x, int y, int z, boolean neighborhood) {
        changeLog.recordBlockChange(x, y, z, neighborhood);
    }

    /**
     * Records a chunk-level change: load, unload, replacement or a full chunk-data refresh.
     * The affected region is the whole chunk column. Both the content version and the lifecycle
     * version are bumped, so a refresh with identical content is still observable.
     */
    public void applyChunkChange(int cx, int cz, String kind) {
        changeLog.recordChunkChange(cx, cz, kind);
    }

    /** PHASE-18 compatibility: block change with no neighborhood information (conservative). */
    public void bumpChunk(int blockX, int blockZ) {
        applyBlockChange(blockX, 0, blockZ, true);
    }

    /** World reset: invalidates every version and clears history. */
    public void bumpWorld() {
        changeLog.reset();
    }

    @Override public boolean supportsChangeTracking() { return hooksComplete(); }

    private boolean hooksComplete() {
        return capabilities.complete();
    }

    /**
     * PHASE-19 compatibility: changes with version > since, or null when the range cannot be
     * proven complete.
     */
    @Override public List<BlockChange> changesSince(long sinceEnvironmentVersion) {
        ChangeRange range = changesBetween(sinceEnvironmentVersion);
        return range.complete() ? range.changes() : null;
    }

    /**
     * PHASE-20: complete change information for (sinceVersion, worldVersion]. Incomplete when
     * hooks are missing, the requested version is in the future, the history was truncated past
     * the requested version, or the records do not cover the live version (unrecorded advance).
     */
    @Override public ChangeRange changesBetween(long sinceVersion) {
        long now = changeLog.worldVersion();
        if (!hooksComplete())
            return ChangeRange.incomplete(sinceVersion, now, "client hooks incomplete: " + capabilities.missing());
        return changeLog.range(sinceVersion);
    }

    @Override public ChunkState chunkState(int blockX, int blockZ) {
        int cx = blockX >> 4, cz = blockZ >> 4;
        if (!world.isChunkLoaded(cx, cz)) return ChunkState.UNLOADED;
        WorldChunk chunk = world.getChunk(cx, cz);
        if (chunk == null) return ChunkState.UNLOADED;
        return chunk.getStatus() == ChunkStatus.FULL ? ChunkState.LOADED : ChunkState.UPDATING;
    }

    /**
     * PHASE-22: real per-position block surface properties for the core environment query.
     * Unloaded/chunk-not-full positions return UNKNOWN (never a default slipperiness); the
     * block's own slipperiness, velocity multiplier and jump velocity multiplier are read from
     * the live block state.
     */
    @Override public io.geopath3d.environment.SurfaceProperties surfacePropertiesAt(int blockX, int blockY, int blockZ) {
        if (blockY < world.getBottomY() || blockY >= world.getBottomY() + world.getHeight())
            return io.geopath3d.environment.SurfaceProperties.UNKNOWN;
        int cx = blockX >> 4, cz = blockZ >> 4;
        if (!world.isChunkLoaded(cx, cz)) return io.geopath3d.environment.SurfaceProperties.UNKNOWN;
        WorldChunk chunk = world.getChunk(cx, cz);
        if (chunk == null || chunk.getStatus() != ChunkStatus.FULL)
            return io.geopath3d.environment.SurfaceProperties.UNKNOWN;
        BlockState state = chunk.getBlockState(new BlockPos(blockX, blockY, blockZ));
        if (state.isAir()) {
            // air has no surface material; the query only needs ground blocks, so report the
            // vanilla air values as a known neutral surface (never the start block's friction).
            return new io.geopath3d.environment.SurfaceProperties(true, 0.6, 1.0, 1.0, 0.0);
        }
        try {
            double slipperiness = state.getBlock().getSlipperiness();
            double velocityMultiplier = state.getBlock().getVelocityMultiplier();
            double jumpMultiplier = state.getBlock().getJumpVelocityMultiplier();
            return new io.geopath3d.environment.SurfaceProperties(true, slipperiness,
                    velocityMultiplier, jumpMultiplier, 0.0);
        } catch (RuntimeException e) {
            return io.geopath3d.environment.SurfaceProperties.UNKNOWN;
        }
    }

    @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) {
        if (blockY < world.getBottomY() || blockY >= world.getBottomY() + world.getHeight()) return null;
        int cx = blockX >> 4, cz = blockZ >> 4;
        if (!world.isChunkLoaded(cx, cz)) return null;
        WorldChunk chunk = world.getChunk(cx, cz);
        if (chunk == null || chunk.getStatus() != ChunkStatus.FULL) return null;
        BlockPos pos = new BlockPos(blockX, blockY, blockZ);
        BlockState state = chunk.getBlockState(pos);
        ShapeContext ctx = currentContext;
        if (ctx == null) throw new IllegalStateException(
                "FabricWorldStateSource requires a real player ShapeContext before reading shapes");
        VoxelShape shape = state.getCollisionShape(world, pos, ctx);
        if (shape == null || shape.isEmpty()) return null;
        List<Box> boxes = shape.getBoundingBoxes();
        if (boxes.isEmpty()) return null;
        List<Shape3D> children = new ArrayList<>(boxes.size());
        for (Box b : boxes) {
            double x0 = blockX + b.minX, y0 = blockY + b.minY, z0 = blockZ + b.minZ;
            double x1 = blockX + b.maxX, y1 = blockY + b.maxY, z1 = blockZ + b.maxZ;
            if (!(x1 > x0) || !(y1 > y0) || !(z1 > z0)) continue;
            children.add(new BoxShape(AABB.of(x0, y0, z0, x1, y1, z1)));
        }
        if (children.isEmpty()) return null;
        return children.size() == 1 ? children.get(0) : new CompoundShape(children);
    }

    private ShapeContext currentContext;
    public void setPlayerContext(ShapeContext ctx) { this.currentContext = ctx; }

    @Override public long environmentVersion() { return changeLog.worldVersion(); }

    @Override public long chunkVersion(int blockX, int blockZ) {
        return changeLog.chunkVersion(blockX >> 4, blockZ >> 4);
    }

    @Override public long chunkLifecycleVersion(int blockX, int blockZ) {
        return changeLog.chunkLifecycleVersion(blockX >> 4, blockZ >> 4);
    }

    @Override public boolean reliableChunkVersions() { return hooksComplete(); }

    @Override public Object worldIdentity() { return world; }

    @Override public String worldDimension() { return String.valueOf(world.getRegistryKey()); }

    @Override public int minY() { return world.getBottomY(); }
    @Override public int maxY() { return world.getBottomY() + world.getHeight() - 1; }

    public ClientWorld world() { return world; }
}
