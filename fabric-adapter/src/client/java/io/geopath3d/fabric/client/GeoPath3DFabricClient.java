package io.geopath3d.fabric.client;

import io.geopath3d.fabric.FabricNavigationService;
import io.geopath3d.fabric.FabricPlayerStateAdapter;
import io.geopath3d.fabric.FabricWorldSnapshotService;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.math.Vector3;
import io.geopath3d.runtime.PlayerState;
import io.geopath3d.planning.SearchBudget;
import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandManager;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientChunkEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientWorldEvents;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.text.Text;

/**
 * PHASE-18 client entry point.
 *
 * Observation mode only: reads the live ClientWorld, plans asynchronously, displays the path.
 * It NEVER moves the player and NEVER modifies the world.
 *
 * Wiring:
 *  - ClientWorldEvents.AFTER_CLIENT_WORLD_CHANGE: world/dimension switch invalidates caches.
 *  - ClientChunkEvents.CHUNK_LOAD / CHUNK_UNLOAD: chunk version bump (chunk replaced/unloaded).
 *  - ClientTickEvents.END_CLIENT_TICK: incremental snapshot slices on the client thread.
 *  - ClientCommandRegistrationCallback: /geopath <x> <y> <z> starts a plan (observation).
 *  - WorldRenderEvents.AFTER_TRANSLUCENT: draws path line + start/goal markers.
 */
public final class GeoPath3DFabricClient implements ClientModInitializer {
    private FabricWorldStateSource source;
    private FabricNavigationService service;
    private FabricWorldSnapshotService collection;
    private Vector3 pendingGoal;
    private long pendingRequest = -1;
    private int pendingTicks;
    private long lastWorldChange;
    private final ClientSelfTest selfTest = new ClientSelfTest();
    private final ClientPerfHarness perf = new ClientPerfHarness();

    @Override public void onInitializeClient() {
        service = new FabricNavigationService();
        ClientWorldEvents.AFTER_CLIENT_WORLD_CHANGE.register((client, world) -> onWorldChanged(world));
        ClientChunkEvents.CHUNK_LOAD.register((world, chunk) -> {
            if (source != null) source.bumpChunk(chunk.getPos().x << 4, chunk.getPos().z << 4);
        });
        ClientChunkEvents.CHUNK_UNLOAD.register((world, chunk) -> {
            if (source != null) source.bumpChunk(chunk.getPos().x << 4, chunk.getPos().z << 4);
        });
        ClientTickEvents.END_CLIENT_TICK.register(this::onClientTick);
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registryAccess) ->
                dispatcher.register(ClientCommandManager.literal("geopath")
                        .then(ClientCommandManager.literal("goto")
                                .then(ClientCommandManager.argument("x", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                                        .then(ClientCommandManager.argument("y", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                                                .then(ClientCommandManager.argument("z", com.mojang.brigadier.arguments.DoubleArgumentType.doubleArg())
                                                        .executes(ctx -> {
                                                            double x = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "x");
                                                            double y = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "y");
                                                            double z = com.mojang.brigadier.arguments.DoubleArgumentType.getDouble(ctx, "z");
                                                            startPlan(ctx.getSource().getClient(), new Vector3(x, y, z));
                                                            return 1;
                                                        })))))));
        WorldRenderEvents.AFTER_TRANSLUCENT.register(PathRenderer::render);
        HudOverlay.register();
    }

    private void onWorldChanged(ClientWorld world) {
        lastWorldChange = System.nanoTime();
        if (service != null) service.cancelActive();
        collection = null;
        pendingGoal = null;
        pendingRequest = -1;
        source = world == null ? null : new FabricWorldStateSource(world, true);
        PathRenderer.clear();
    }

    private void startPlan(MinecraftClient client, Vector3 goal) {
        if (client.world == null || client.player == null) return;
        if (source == null || source.world() != client.world) onWorldChanged(client.world);
        // request region: start, goal, player box and a safety margin, capped to loaded chunks later
        PlayerState player = FabricPlayerStateAdapter.capture(client.player);
        if (!player.groundNavigationEligible()) {
            client.player.sendMessage(Text.literal("[GeoPath3D] player state not eligible for ground navigation"), false);
            return;
        }
        int margin = 4;
        int minX = (int) Math.floor(Math.min(player.x(), goal.x())) - margin;
        int maxX = (int) Math.ceil(Math.max(player.x(), goal.x())) + margin;
        int minZ = (int) Math.floor(Math.min(player.z(), goal.z())) - margin;
        int maxZ = (int) Math.ceil(Math.max(player.z(), goal.z())) + margin;
        int minY = (int) Math.floor(Math.min(player.y(), goal.y())) - 4;
        int maxY = (int) Math.ceil(Math.max(player.y(), goal.y())) + 4;
        pendingGoal = goal;
        pendingRequest = service.newRequestId();
        pendingTicks = 0;
        collection = service.startCollection(source, minX, minY, minZ, maxX, maxY, maxZ, 0.5, 4096, client.player);
        PathRenderer.setStatus("collecting...");
    }

    private void onClientTick(MinecraftClient client) {
        selfTest.tick(client);
        if (ClientPerfHarness.enabled()) {
            perf.tick(client);
            if (perf.done() && client.world != null) { perf.write(); client.scheduleStop(); }
        }
        if (client.world == null || client.player == null || source == null) return;
        if (source.world() != client.world) { onWorldChanged(client.world); return; }
        if (collection == null || pendingGoal == null) return;
        // client thread: bounded slice per tick (never a full-world scan in one tick)
        boolean done = collection.collectSlice(4096);
        pendingTicks++;
        if (collection.isCancelled()) { collection = null; pendingGoal = null; return; }
        if (!done) { PathRenderer.setStatus("collecting " + collection.scannedBlocks() + " blocks"); return; }
        PlayerState player = FabricPlayerStateAdapter.capture(client.player);
        FabricWorldSnapshotService doneCollection = collection;
        collection = null;
        Vector3 goal = pendingGoal;
        pendingGoal = null;
        long reqId = pendingRequest;
        service.submit(doneCollection, player, goal, 0.5, SearchBudget.unlimited()).thenAccept(res -> {
            // completion is delivered on the planner thread; final gate runs on the client thread
            client.execute(() -> {
                if (client.world == null || client.player == null) return;
                PlayerState now = FabricPlayerStateAdapter.capture(client.player);
                var accepted = service.acceptResult(res, client.world, now,
                        doneCollection.buildResult().snapshot().revision(), String.valueOf(client.world.getRegistryKey()));
                PathRenderer.accept(accepted, now, doneCollection);
            });
        });
    }
}
