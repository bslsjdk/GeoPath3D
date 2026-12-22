package io.geopath3d.fabric;

import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.geometry.CompoundShape;
import io.geopath3d.geometry.Shape3D;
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
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * PHASE-18: live ClientWorld -> GeoPath3D WorldStateSource.
 *
 * Thread rule: ALL methods that touch the ClientWorld MUST be called on the client thread.
 * The snapshot collector does this; the planner only sees immutable snapshots.
 *
 * Chunk state:
 *  - LOADED  : ClientWorld.isChunkLoaded(cx,cz) and a WorldChunk with FULL status is present.
 *  - UPDATING: the chunk exists but is not FULL (client chunk still receiving/updating).
 *  - UNLOADED: no chunk at all.
 * We never call getChunk(..., create=true) or any API that could load/generate a chunk.
 *
 * Block updates: we do not (and cannot cheaply) observe every packet from here; instead the
 * adapter tracks a per-chunk version map that is bumped by the Fabric runtime event hooks
 * (block updates, chunk load/unload, world change). If the caller has not wired those hooks,
 * reliableChunkVersions() is false and the provider falls back to conservative global
 * invalidation. This adapter reports reliable versions ONLY when the update hooks are installed
 * and the world is bound.
 */
public final class FabricWorldStateSource implements WorldStateSource {
    private final ClientWorld world;
    private final boolean hooksInstalled;
    // Weak registry so the event hooks can find the source for a world without a global leak.
    private static final java.util.Map<ClientWorld, FabricWorldStateSource> SOURCES =
            java.util.Collections.synchronizedMap(new java.util.WeakHashMap<>());
    public static FabricWorldStateSource forWorld(ClientWorld world) { return SOURCES.get(world); }
    private final Map<Long, Long> chunkVersions = new HashMap<>();
    private long nextChunkVersion = 1;
    private long worldVersion = 1;
    // PHASE-19: bounded history of block change positions with the environment version at which
    // they happened, so execution can tell corridor changes from unrelated world churn.
    private static final int MAX_CHANGE_HISTORY = 4096;
    private final java.util.ArrayDeque<ChangeRecord> changeHistory = new java.util.ArrayDeque<>();
    private long earliestTrackedVersion = 1;
    private boolean historyTruncated;
    private record ChangeRecord(int x, int y, int z, long version) {}

    /** Called by the runtime event hooks for a real block change (not chunk load/unload). */
    public void recordBlockChange(int x, int y, int z) {
        long v = worldVersion;
        changeHistory.addLast(new ChangeRecord(x, y, z, v));
        while (changeHistory.size() > MAX_CHANGE_HISTORY) {
            changeHistory.removeFirst();
            historyTruncated = true;
        }
        if (historyTruncated && !changeHistory.isEmpty())
            earliestTrackedVersion = changeHistory.peekFirst().version();
    }

    @Override public boolean supportsChangeTracking() { return hooksInstalled; }

    @Override public java.util.List<BlockChange> changesSince(long sinceEnvironmentVersion) {
        if (!hooksInstalled) return null;
        if (historyTruncated && sinceEnvironmentVersion < earliestTrackedVersion) return null;
        java.util.List<BlockChange> out = new java.util.ArrayList<>();
        for (ChangeRecord r : changeHistory)
            if (r.version() > sinceEnvironmentVersion) out.add(new BlockChange(r.x(), r.y(), r.z(), r.version()));
        return out;
    }

    public FabricWorldStateSource(ClientWorld world, boolean hooksInstalled) {
        if (world == null) throw new IllegalArgumentException("world required");
        this.world = world;
        this.hooksInstalled = hooksInstalled;
        SOURCES.put(world, this);
    }

    private static long ckey(int cx, int cz) { return ((long) cx << 32) | (cz & 0xFFFFFFFFL); }

    /** Called by the runtime event hooks on the client thread after a block/chunk change. */
    public void bumpChunk(int blockX, int blockZ) {
        chunkVersions.put(ckey(blockX >> 4, blockZ >> 4), nextChunkVersion++);
        worldVersion++;
    }

    public void bumpWorld() { worldVersion++; chunkVersions.clear(); }

    @Override public ChunkState chunkState(int blockX, int blockZ) {
        int cx = blockX >> 4, cz = blockZ >> 4;
        // isChunkLoaded is a pure client-side check; it never requests or loads a chunk.
        if (!world.isChunkLoaded(cx, cz)) return ChunkState.UNLOADED;
        WorldChunk chunk = world.getChunk(cx, cz); // client map lookup, no loading
        if (chunk == null) return ChunkState.UNLOADED;
        return chunk.getStatus() == ChunkStatus.FULL ? ChunkState.LOADED : ChunkState.UPDATING;
    }

    @Override public Shape3D collisionShapeAt(int blockX, int blockY, int blockZ) {
        if (blockY < world.getBottomY() || blockY >= world.getBottomY() + world.getHeight()) return null;
        int cx = blockX >> 4, cz = blockZ >> 4;
        if (!world.isChunkLoaded(cx, cz)) return null; // never read/load unknown chunk
        WorldChunk chunk = world.getChunk(cx, cz);
        if (chunk == null || chunk.getStatus() != ChunkStatus.FULL) return null;
        BlockPos pos = new BlockPos(blockX, blockY, blockZ);
        BlockState state = chunk.getBlockState(pos);
        // REAL player CollisionContext (set by the runtime service before collection);
        // never CollisionContext.empty()/absent().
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

    // Player context is supplied by the runtime service on the client thread (never from a worker).
    private ShapeContext currentContext;
    public void setPlayerContext(ShapeContext ctx) { this.currentContext = ctx; }

    @Override public long environmentVersion() { return worldVersion; }

    @Override public long chunkVersion(int blockX, int blockZ) {
        return chunkVersions.getOrDefault(ckey(blockX >> 4, blockZ >> 4), 0L);
    }

    @Override public boolean reliableChunkVersions() { return hooksInstalled; }

    @Override public Object worldIdentity() { return world; }

    @Override public String worldDimension() { return String.valueOf(world.getRegistryKey()); }

    @Override public int minY() { return world.getBottomY(); }
    @Override public int maxY() { return world.getBottomY() + world.getHeight() - 1; }

    public ClientWorld world() { return world; }
}
