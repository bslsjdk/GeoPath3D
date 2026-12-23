package io.geopath3d.fabric.client;

import io.geopath3d.action.ClientCalibration;
import io.geopath3d.action.EnvironmentMotionQuery;
import io.geopath3d.action.MotionParameters;
import io.geopath3d.environment.CollisionWorld;
import io.geopath3d.fabric.FabricWorldStateSource;
import io.geopath3d.fabric.LiveEnvironmentMotionQuery;
import io.geopath3d.fabric.MinecraftMotionParameters;
import io.geopath3d.fabric.PlayerInputAdapter;
import io.geopath3d.geometry.AABB;
import io.geopath3d.geometry.BoxShape;
import io.geopath3d.math.Vector3;
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.block.SlabBlock;
import net.minecraft.block.enums.SlabType;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.client.world.ClientWorld;
import net.minecraft.util.math.BlockPos;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;

/**
 * PHASE-22 real-client per-tick motion calibration (-Dgeopath3d.phase22cal=1).
 *
 * Runs in the real Minecraft 1.21.1 Fabric client. For each of 10 scenarios it builds a real
 * block arena, drives the real player through the vanilla input/physics path (PlayerInputAdapter,
 * no coordinate writes during capture), records every tick (position, velocity, onGround, yaw,
 * forward/sideways/jump, collision flags, block material slipperiness, stepHeight, jumpVelocity,
 * gravity, phase) and replays the recorded initial state + inputs through JumpDynamics. The
 * report contains e_p/e_v per tick, landing tick/point errors, collision mismatches and the
 * observed error bounds. Output: JSON (-Dgeopath3d.phase22cal.out).
 */
public final class ClientPhase22Calibration {
    public static boolean enabled() { return System.getProperty("geopath3d.phase22cal") != null; }

    private static final String[] NAMES = {
            "flat_walk_forward", "walk_different_direction", "stop_and_glide", "slab_step_up",
            "slab_step_down", "stairs_continuous", "jump_one_block", "fall_different_height",
            "material_transition", "ceiling_overhead"
    };

    private final List<String> events = new ArrayList<>();
    private final List<String> results = new ArrayList<>();
    private final PlayerInputAdapter input = new PlayerInputAdapter();
    private final LiveEnvironmentMotionQuery[] liveQuery = new LiveEnvironmentMotionQuery[1];
    private final List<ClientCalibration.TickRecord> records = new ArrayList<>();
    private ClientWorld boundWorld;
    private int scenario;
    private int ticks, scenarioTicks, setupTicks, runTicks;
    private int stage;
    private boolean finished, arenaBuilt;
    private int ax, ay, az;
    private double startX, startY, startZ;
    private float baseYaw;
    private MotionParameters params;
    private FabricWorldStateSource source;
    private String setupNote = "";
    private long quietVersion = -1;
    private int quietTicks;

    public void tick(MinecraftClient client) {
        if (!enabled() || finished) return;
        ticks++;
        if (ticks > 60000) { finish(client, "timeout"); return; }
        if (client.world == null || client.player == null) return;
        ClientWorld world = client.world;
        ClientPlayerEntity player = client.player;
        try {
            if (source == null || boundWorld != world) {
                source = new FabricWorldStateSource(world);
                boundWorld = world;
                liveQuery[0] = new LiveEnvironmentMotionQuery(world);
            }
            switch (stage) {
                case 0 -> init(client, world, player);
                case 1 -> setup(client, world, player);
                case 2 -> run(client, world, player);
                default -> { }
            }
        } catch (Throwable t) {
            event("error: " + t);
            fail(client, "error:" + t);
        }
    }

    private void init(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        if (scenario >= NAMES.length) { finish(client, "done"); return; }
        if (!player.isOnGround() || player.getVelocity().horizontalLengthSquared() > 0.001) return;
        if (!arenaBuilt) {
            ax = (int) Math.floor(player.getX());
            ay = (int) Math.floor(player.getY());
            az = (int) Math.floor(player.getZ());
            buildBase(client);
            arenaBuilt = true;
            setupTicks = 0;
            stage = 1;
            return;
        }
        stage = 1;
        setupTicks = 0;
        quietVersion = -1;
        quietTicks = 0;
    }

    private void buildBase(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.setDifficulty(net.minecraft.world.Difficulty.PEACEFUL, true);
        server.execute(() -> {
            var w = server.getOverworld();
            if (w == null) return;
            var stone = Blocks.STONE.getDefaultState();
            var air = Blocks.AIR.getDefaultState();
            for (int dx = -8; dx <= 12; dx++)
                for (int dz = -6; dz <= 6; dz++) {
                    for (int dy = 0; dy <= 6; dy++)
                        w.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), air);
                    w.setBlockState(new BlockPos(ax + dx, ay - 1, az + dz), stone);
                }
        });
    }

    private void buildScenario(MinecraftClient client) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        server.execute(() -> {
            var w = server.getOverworld();
            if (w == null) return;
            var stone = Blocks.STONE.getDefaultState();
            var air = Blocks.AIR.getDefaultState();
            var ice = Blocks.PACKED_ICE.getDefaultState();
            // reset the capture area to flat stone, air above
            for (int dx = -8; dx <= 12; dx++)
                for (int dz = -6; dz <= 6; dz++) {
                    for (int dy = 0; dy <= 6; dy++)
                        w.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), air);
                    w.setBlockState(new BlockPos(ax + dx, ay - 1, az + dz), stone);
                }
            switch (scenario) {
                case 3 -> { // slab step up at dx=2 (bottom slab, top +0.5)
                    for (int dz = -2; dz <= 2; dz++) {
                        w.setBlockState(new BlockPos(ax + 2, ay, az + dz),
                                Blocks.STONE_SLAB.getDefaultState().with(SlabBlock.TYPE, SlabType.BOTTOM));
                        w.setBlockState(new BlockPos(ax + 3, ay, az + dz),
                                Blocks.STONE_SLAB.getDefaultState().with(SlabBlock.TYPE, SlabType.BOTTOM));
                    }
                }
                case 4 -> { // slab platform (top +0.5) at dx 0..2, player stands on it, steps down
                    for (int dx = 0; dx <= 2; dx++)
                        for (int dz = -2; dz <= 2; dz++)
                            w.setBlockState(new BlockPos(ax + dx, ay, az + dz),
                                    Blocks.STONE_SLAB.getDefaultState().with(SlabBlock.TYPE, SlabType.BOTTOM));
                }
                case 5 -> { // 3 stairs: +0.5, +1.0, +1.5
                    for (int dz = -2; dz <= 2; dz++) {
                        w.setBlockState(new BlockPos(ax + 2, ay, az + dz),
                                Blocks.STONE_SLAB.getDefaultState().with(SlabBlock.TYPE, SlabType.BOTTOM));
                        w.setBlockState(new BlockPos(ax + 3, ay, az + dz), stone);
                        w.setBlockState(new BlockPos(ax + 4, ay + 1, az + dz), stone);
                    }
                }
                case 6 -> { // single block platform at dx=2..3
                    for (int dx = 2; dx <= 3; dx++)
                        for (int dz = -2; dz <= 2; dz++)
                            w.setBlockState(new BlockPos(ax + dx, ay, az + dz), stone);
                }
                case 7 -> { // raised platform (3 blocks high) for a real fall: dx 2..4 top at +3
                    for (int dx = 2; dx <= 4; dx++)
                        for (int dz = -2; dz <= 2; dz++)
                            for (int dy = 0; dy <= 2; dy++)
                                w.setBlockState(new BlockPos(ax + dx, ay + dy, az + dz), stone);
                }
                case 8 -> { // stone at dx<=0, packed ice at dx>=1
                    for (int dx = 1; dx <= 8; dx++)
                        for (int dz = -2; dz <= 2; dz++)
                            w.setBlockState(new BlockPos(ax + dx, ay - 1, az + dz), ice);
                }
                case 9 -> { // ceiling at ay+2 over dx 1..4
                    for (int dx = 1; dx <= 4; dx++)
                        for (int dz = -2; dz <= 2; dz++)
                            w.setBlockState(new BlockPos(ax + dx, ay + 2, az + dz), stone);
                }
                default -> { }
            }
        });
    }

    private void teleportToStart(MinecraftClient client, double x, double y, double z, float yaw) {
        if (client.getServer() == null) return;
        var server = client.getServer();
        var sp = server.getPlayerManager().getPlayer(client.player.getUuid());
        if (sp != null) server.execute(() -> sp.teleport(server.getOverworld(), x, y, z, yaw, 0f));
    }

    private void setup(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        setupTicks++;
        if (setupTicks == 1) {
            buildScenario(client);
            double sx = ax + 0.5, sy = ay, sz = az + 0.5;
            float yaw = 0f;
            switch (scenario) {
                case 1 -> { yaw = 90f; sx = ax + 0.5; sz = az + 0.5; }
                case 4 -> { sx = ax + 0.5; sy = ay + 0.5; sz = az + 0.5; }
                case 7 -> { sx = ax + 2.5; sy = ay + 3.0; sz = az + 0.5; }
                default -> { }
            }
            baseYaw = yaw;
            startX = sx; startY = sy; startZ = sz;
            teleportToStart(client, sx, sy, sz, yaw);
            return;
        }
        if (setupTicks < 15) return;
        // wait until the world is quiet and the player is stationary on the ground
        long v = source.environmentVersion();
        if (v != quietVersion) { quietVersion = v; quietTicks = 0; return; }
        quietTicks++;
        boolean stationary = player.getVelocity().horizontalLengthSquared() < 0.0004 && player.isOnGround();
        boolean atStart = Math.hypot(player.getX() - startX, player.getZ() - startZ) < 0.6
                && Math.abs(player.getY() - startY) < 0.3;
        if (!stationary || !atStart || quietTicks < 20) {
            if (setupTicks > 600) { fail(client, "setup-timeout"); }
            return;
        }
        // snapshot for the model collision world (real block shapes + surface properties)
        source.setPlayerContext(net.minecraft.block.ShapeContext.of(player));
        try {
            var collector = new io.geopath3d.runtime.IncrementalSnapshotCollector(source, world,
                    String.valueOf(world.getRegistryKey()),
                    ax - 8, ay - 2, az - 6, ax + 12, ay + 7, az + 6, 4096);
            for (int i = 0; i < 2000 && !collector.isComplete(); i++) collector.collectSlice(4096);
            if (!collector.isComplete()) { fail(client, "snapshot-incomplete"); return; }
            snapshot = collector.build().snapshot();
        } catch (RuntimeException e) {
            fail(client, "snapshot-failed:" + e.getMessage());
            return;
        }
        params = MinecraftMotionParameters.fromPlayer(player, world);
        records.clear();
        runTicks = 0;
        scenarioTicks = 0;
        input.begin(player);
        input.setYaw(player, baseYaw);
        lastForward = 0; lastSideways = 0; lastJump = false;
        stage = 2;
    }

    private io.geopath3d.environment.EnvironmentSnapshot snapshot;

    /** Scenario scripted input for tick index (0-based transition into tick+1). */
    private double[] script(int t) {
        double forward = 0, sideways = 0; boolean jump = false;
        switch (scenario) {
            case 0 -> forward = t < 20 ? 1.0 : 0.0;
            case 1 -> forward = t < 20 ? 1.0 : 0.0;
            case 2 -> forward = t < 8 ? 1.0 : 0.0;
            case 3 -> forward = t < 15 ? 1.0 : 0.0;
            case 4 -> forward = t < 10 ? 1.0 : 0.0;
            case 5 -> forward = t < 30 ? 1.0 : 0.0;
            case 6 -> { forward = t < 20 ? 1.0 : 0.0; jump = t == 0; }
            case 7 -> forward = t < 10 ? 1.0 : 0.0;
            case 8 -> forward = t < 25 ? 1.0 : 0.0;
            case 9 -> { forward = t < 12 ? 1.0 : 0.0; jump = t == 0; }
            default -> { }
        }
        return new double[]{forward, sideways, jump ? 1 : 0};
    }

    private int scenarioLength() {
        return switch (scenario) {
            case 0, 1 -> 26;
            case 2 -> 22;
            case 3, 4 -> 26;
            case 5 -> 40;
            case 6, 9 -> 30;
            case 7 -> 26;
            case 8 -> 34;
            default -> 30;
        };
    }

    private double lastForward, lastSideways;
    private boolean lastJump;

    private void run(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        scenarioTicks++;
        if (scenarioTicks > 600) { fail(client, "run-timeout"); return; }
        // Record the input values that the vanilla movement of THIS tick actually consumed
        // (reported by the injected input), never the scripted intent: that removes any one-tick
        // skew between when the harness applies input and when the client runs movement.
        double[] used = input.lastUsed();
        record(player, scenarioTicks - 1, used[0], used[1], used[2] > 0);
        int t = runTicks;
        if (t >= scenarioLength()) {
            finishScenario(client, world, player);
            return;
        }
        double[] s = script(t);
        input.apply(s[0], s[1], s[2] > 0);
        lastForward = s[0]; lastSideways = s[1]; lastJump = s[2] > 0;
        runTicks++;
    }

    private void record(ClientPlayerEntity player, int tick, double forward, double sideways, boolean jump) {
        double slipperiness = liveQuery[0].slipperinessUnder(new Vector3(player.getX(), player.getY(), player.getZ()));
        float yaw = player.getYaw();
        records.add(new ClientCalibration.TickRecord(tick,
                new Vector3(player.getX(), player.getY(), player.getZ()),
                new Vector3(player.getVelocity().x, player.getVelocity().y, player.getVelocity().z),
                player.isOnGround(), yaw, forward, sideways, jump,
                player.horizontalCollision, player.verticalCollision, player.groundCollision,
                slipperiness, player.getStepHeight(), jumpVelocityOf(player), player.getFinalGravity(),
                NAMES[scenario]));
    }

    private static double jumpVelocityOf(ClientPlayerEntity player) {
        double v = player.getAttributeValue(net.minecraft.entity.attribute.EntityAttributes.GENERIC_JUMP_STRENGTH);
        var boost = player.getStatusEffect(net.minecraft.entity.effect.StatusEffects.JUMP_BOOST);
        if (boost != null) v += 0.1 * (boost.getAmplifier() + 1);
        return v;
    }

    private void finishScenario(MinecraftClient client, ClientWorld world, ClientPlayerEntity player) {
        input.release();
        // The recorded transition into tick k used the input of tick k-1; the model consumes
        // record[i]'s input for the transition i-1 -> i. Records carry the input observed after
        // the vanilla tick, so shift: build the model list where record[i].forward is the input
        // applied during transition into tick i+1. To keep the model aligned, use the scripted
        // input sequence directly from the records' own applied values.
        List<ClientCalibration.TickRecord> aligned = records;
        CollisionWorld cw = new CollisionWorld(snapshot);
        BoxShape body = new BoxShape(AABB.of(-player.getWidth() / 2, 0, -player.getWidth() / 2,
                player.getWidth() / 2, player.getHeight(), player.getWidth() / 2));
        EnvironmentMotionQuery env = new io.geopath3d.action.SnapshotMotionQuery(snapshot);
        ClientCalibration.Result r = ClientCalibration.compare(aligned, params, cw, body, env);
        results.add("{\"scenario\":\"" + NAMES[scenario] + "\",\"supported\":" + r.supported()
                + ",\"reason\":\"" + esc(r.reason()) + "\",\"ticks\":" + aligned.size()
                + ",\"maxPositionError\":" + r.maxPositionError()
                + ",\"meanPositionError\":" + r.meanPositionError()
                + ",\"maxVelocityError\":" + r.maxVelocityError()
                + ",\"landingTickReal\":" + r.landingTickReal()
                + ",\"landingTickModel\":" + r.landingTickModel()
                + ",\"landingPointError\":" + r.landingPointError()
                + ",\"collisionMismatches\":" + r.collisionMismatches()
                + ",\"onGroundMismatches\":" + r.onGroundMismatches()
                + ",\"errors\":[" + errorsJson(r) + "]}");
        event("RESULT " + NAMES[scenario] + " supported=" + r.supported()
                + " maxPos=" + r.maxPositionError() + " maxVel=" + r.maxVelocityError()
                + " landingReal=" + r.landingTickReal() + " landingModel=" + r.landingTickModel()
                + " collisions=" + r.collisionMismatches() + " onGround=" + r.onGroundMismatches());
        scenario++;
        stage = 0;
        setupTicks = 0;
        if (scenario >= NAMES.length) finish(client, "done");
    }

    private static String errorsJson(ClientCalibration.Result r) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < r.errors().size(); i++) {
            var e = r.errors().get(i);
            if (i > 0) sb.append(',');
            sb.append("{\"t\":").append(e.tick()).append(",\"ep\":").append(e.positionError())
                    .append(",\"ev\":").append(e.velocityError()).append(",\"og\":").append(e.onGroundMatch())
                    .append(",\"col\":").append(e.collisionMatch()).append('}');
        }
        return sb.toString();
    }

    private void fail(MinecraftClient client, String why) {
        event("FAIL " + NAMES[Math.min(scenario, NAMES.length - 1)] + ": " + why);
        results.add("{\"scenario\":\"" + NAMES[Math.min(scenario, NAMES.length - 1)]
                + "\",\"supported\":false,\"reason\":\"" + esc(why) + "\",\"ticks\":0,"
                + "\"maxPositionError\":-1,\"meanPositionError\":-1,\"maxVelocityError\":-1,"
                + "\"landingTickReal\":-1,\"landingTickModel\":-1,\"landingPointError\":-1,"
                + "\"collisionMismatches\":-1,\"onGroundMismatches\":-1,\"errors\":[]}");
        scenario++;
        stage = 0;
        setupTicks = 0;
        if (scenario >= NAMES.length) finish(client, "done");
    }

    private void event(String msg) {
        events.add(msg);
        System.out.println("[GeoPath3D][phase22cal] " + msg);
        if (events.size() % 5 == 0) appendProgress(msg);
    }

    private void appendProgress(String msg) {
        try (FileWriter fw = new FileWriter(outPath() + ".progress", true)) {
            fw.write(ticks + " " + msg + "\n");
        } catch (Exception ignored) { }
    }

    private String outPath() {
        return System.getProperty("geopath3d.phase22cal.out", "phase22cal.json");
    }

    private void finish(MinecraftClient client, String kind) {
        if (finished) return;
        finished = true;
        input.release();
        try (PrintWriter w = new PrintWriter(new FileWriter(outPath()))) {
            w.println("{");
            w.println("  \"kind\": \"" + kind + "\",");
            w.println("  \"ticks\": " + ticks + ",");
            w.println("  \"scenarios\": [");
            for (int i = 0; i < results.size(); i++)
                w.println("    " + results.get(i) + (i + 1 < results.size() ? "," : ""));
            w.println("  ],");
            w.println("  \"events\": [");
            for (int i = 0; i < events.size(); i++)
                w.println("    \"" + esc(events.get(i)) + "\"" + (i + 1 < events.size() ? "," : ""));
            w.println("  ]");
            w.println("}");
        } catch (Exception e) {
            try { java.nio.file.Files.writeString(java.nio.file.Path.of(outPath() + ".err"), String.valueOf(e)); } catch (Exception ignored) { }
        }
        client.scheduleStop();
    }

    private static String esc(String s) {
        return s == null ? "" : s.replace("\\", "\\\\").replace("\"", "\\\"");
    }
}
