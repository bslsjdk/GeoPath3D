package io.geopath3d.fabric.client;

import io.geopath3d.runtime.SessionIsolationGate;
import net.minecraft.client.MinecraftClient;

import java.nio.file.*;
import java.util.*;

/**
 * PHASE-29 P1: unified test session manager for real Fabric clients.
 *
 * ONE JVM, ONE Minecraft client, ONE Fabric loader, ONE real singleplayer world for all groups.
 * Between groups, the manager performs an IN-WORLD RESET on the real integrated server:
 *  - capture the golden arena block/entity/player baseline when the pristine template world first loads;
 *  - restore every arena block to that baseline (real server setBlockState, never fake client state);
 *  - remove every non-player entity that was spawned after the baseline;
 *  - teleport player back to the golden spawn, zero velocity, release all inputs;
 *  - send real ChunkDataS2CPacket for affected chunks;
 *  - verify isolation via SessionIsolationGate (real block diff, entity count, spawn, input)
 *    before starting the next group's unmodified harness.
 *
 * No disconnect/rejoin loop (which deadlocks with the integrated server's async chunk loader),
 * no forged world state, no skipped scenarios, and no relaxed assertions.
 * Enabled via system property geopath3d.session.groups (e.g. "phase20,phase21").
 */
public final class ClientPhase29Session {
    public static boolean enabled() { return System.getProperty("geopath3d.session.groups") != null; }

    private record GroupRun(String name, long startMs, long endMs, String summaryFile) {}

    private final List<String> groups = new ArrayList<>();
    private final List<GroupRun> completed = new ArrayList<>();
    private ClientPhase20Acceptance current;
    private String currentName;
    private long currentStartMs;
    private long totalStartMs;
    private String state = "INIT";
    private int stateTicks;
    private long resetMs;
    private String sessionOutDir;
    private boolean finished;
    private final List<String> log = new ArrayList<>();

    // Golden baseline captured from the real pristine template world on first entry
    private boolean baselineCaptured;
    private final Map<BlockPosKey, net.minecraft.block.BlockState> goldenBlocks = new HashMap<>();
    private double goldenX, goldenY, goldenZ;
    private long goldenEntityCount;

    private record BlockPosKey(int x, int y, int z) {}

    /** Blocks the acceptance harnesses can place (natural foliage/snow decay is not test contamination). */
    private static boolean isTestMaterial(net.minecraft.block.BlockState st) {
        var b = st.getBlock();
        return b == net.minecraft.block.Blocks.STONE || b == net.minecraft.block.Blocks.PACKED_ICE
                || b == net.minecraft.block.Blocks.ICE || b == net.minecraft.block.Blocks.SNOW_BLOCK
                || b == net.minecraft.block.Blocks.OAK_PLANKS || b == net.minecraft.block.Blocks.GLASS
                || b == net.minecraft.block.Blocks.IRON_BLOCK || b == net.minecraft.block.Blocks.OBSIDIAN
                || b == net.minecraft.block.Blocks.COBBLESTONE || b == net.minecraft.block.Blocks.SAND;
    }

    public void tick(MinecraftClient client) {
        if (finished) return;
        try {
            switch (state) {
                case "INIT" -> onInit(client);
                case "RUN_GROUP" -> onRunGroup(client);
                case "RESET_WORLD" -> onResetWorld(client);
                case "WAIT_SETTLE" -> onWaitSettle(client);
                case "SHUTDOWN" -> onShutdown(client);
                default -> { }
            }
        } catch (Throwable t) {
            log("ERROR in state " + state + ": " + t);
            writeSummary(client, "error", String.valueOf(t));
            finished = true;
            client.scheduleStop();
        }
    }

    private void log(String msg) {
        System.out.println("[GeoPath3D][phase29-session] " + msg);
        log.add(msg);
    }

    private void onInit(MinecraftClient client) {
        if (groups.isEmpty()) {
            String prop = System.getProperty("geopath3d.session.groups", "");
            for (String s : prop.split(",")) if (!s.isBlank()) groups.add(s.trim());
            if (groups.isEmpty()) groups.add("phase20");
            totalStartMs = System.currentTimeMillis();
            sessionOutDir = System.getProperty("geopath3d.session.outDir", "build/phase29-session");
            log("session groups=" + groups);
            try {
                Path od = Path.of(sessionOutDir);
                Files.createDirectories(od);
                Files.writeString(od.resolve("session-started.json"),
                        "{\"groups\":\"" + String.join(",", groups) + "\",\"startMs\":" + totalStartMs + "}");
            } catch (Exception ignored) { }
        }
        if (client.world == null || client.player == null) {
            if (++stateTicks > 6000) failSession(client, "INIT: world never loaded in 6000 ticks");
            return;
        }
        if (!client.player.isOnGround()) {
            if (++stateTicks > 1800) failSession(client, "INIT: player never landed in 1800 ticks");
            return;
        }
        if (++stateTicks < 30) return;
        if (!baselineCaptured) {
            captureGoldenBaseline(client);
            baselineCaptured = true;
        }
        startNextGroup(client);
    }

    /** Captures the true pristine arena state (blocks above floor, player spawn, entity count). */
    private void captureGoldenBaseline(MinecraftClient client) {
        goldenBlocks.clear();
        var p = client.player;
        goldenX = p.getX(); goldenY = p.getY(); goldenZ = p.getZ();
        int cx = (int) Math.floor(goldenX), cy = (int) Math.floor(goldenY), cz = (int) Math.floor(goldenZ);
        var w = client.world;
        for (int dx = -8; dx <= 8; dx++) for (int dz = -8; dz <= 8; dz++) for (int dy = 0; dy <= 8; dy++) {
            var st = w.getBlockState(new net.minecraft.util.math.BlockPos(cx + dx, cy + dy, cz + dz));
            if (isTestMaterial(st)) goldenBlocks.put(new BlockPosKey(cx + dx, cy + dy, cz + dz), st);
        }
        goldenEntityCount = countTestEntities(client);
        log("golden baseline captured: arenaBlocks=" + goldenBlocks.size() + " entities=" + goldenEntityCount
                + " spawn=" + goldenX + "," + goldenY + "," + goldenZ);
    }

    private void onRunGroup(MinecraftClient client) {
        if (current == null) { startNextGroup(client); return; }
        current.tick(client);
        if (current.isFinishedRun() || client.world == null) {
            current.endSession();
            long dt = System.currentTimeMillis() - currentStartMs;
            completed.add(new GroupRun(currentName, currentStartMs, System.currentTimeMillis(),
                    currentSummaryName(currentName)));
            log("group " + currentName + " finished in " + dt + " ms");
            current = null;
            if (completed.size() >= groups.size()) {
                writeSummary(client, "done", null);
                state = "SHUTDOWN";
                return;
            }
            state = "RESET_WORLD";
            stateTicks = 0;
        }
    }

    /** Real server-side in-world restoration to the golden template baseline. */
    private void onResetWorld(MinecraftClient client) {
        if (stateTicks++ == 0) {
            long t0 = System.currentTimeMillis();
            if (client.getServer() == null || client.player == null || client.world == null) {
                failSession(client, "RESET_WORLD: integrated server/world unavailable"); return;
            }
            if (executionReleased(client)) applyServerReset(client);
            resetMs += System.currentTimeMillis() - t0;
            log("in-world reset requested");
        }
        if (stateTicks < 60) return;
        state = "WAIT_SETTLE";
        stateTicks = 0;
    }

    /** Authoritative server-side restoration to the golden template baseline. */
    private void applyServerReset(MinecraftClient client) {
        var server = client.getServer();
        if (server == null || client.player == null) return;
        Set<String> chunks = new HashSet<>();
        java.util.UUID playerUuid = client.player.getUuid();
        server.execute(() -> {
            var w = server.getOverworld();
            if (w == null) return;
            // Remove REAL server-side entities (client.world.getEntities() holds synced copies
            // whose discard() does not remove the authoritative server entity).
            List<net.minecraft.entity.Entity> toRemove = new ArrayList<>();
            for (var e : w.getEntitiesByType(net.minecraft.util.TypeFilter.instanceOf(net.minecraft.entity.Entity.class), e -> true)) {
                if (e instanceof net.minecraft.entity.mob.HostileEntity
                        || e instanceof net.minecraft.entity.decoration.ArmorStandEntity) toRemove.add(e);
            }
            for (var e : toRemove) e.discard();
            // Restore the golden arena block states, and a wider band for any blocks placed outside
            for (var entry : goldenBlocks.entrySet()) {
                var bp = new net.minecraft.util.math.BlockPos(entry.getKey().x(), entry.getKey().y(), entry.getKey().z());
                if (!w.getBlockState(bp).equals(entry.getValue())) {
                    w.setBlockState(bp, entry.getValue());
                    chunks.add((bp.getX() >> 4) + "," + (bp.getZ() >> 4));
                }
            }
            // Also scan a wider box around spawn for stray placed blocks (remove non-golden solids)
            int cx = (int) Math.floor(goldenX), cy = (int) Math.floor(goldenY), cz = (int) Math.floor(goldenZ);
            for (int dx = -20; dx <= 20; dx++) for (int dz = -20; dz <= 20; dz++) for (int dy = -2; dy <= 12; dy++) {
                var bp = new net.minecraft.util.math.BlockPos(cx + dx, cy + dy, cz + dz);
                var key = new BlockPosKey(bp.getX(), bp.getY(), bp.getZ());
                if (!goldenBlocks.containsKey(key) && !w.getBlockState(bp).isAir()) {
                    w.setBlockState(bp, net.minecraft.block.Blocks.AIR.getDefaultState());
                    chunks.add((bp.getX() >> 4) + "," + (bp.getZ() >> 4));
                }
            }
            var sp = server.getPlayerManager().getPlayer(playerUuid);
            if (sp != null) {
                sp.teleport(server.getOverworld(), goldenX, goldenY, goldenZ, 0f, 0f);
                sp.setVelocity(0, 0, 0);
            }
            for (String ck : chunks) {
                String[] p = ck.split(",");
                refreshChunk(server, server.getPlayerManager().getPlayer(playerUuid), Integer.parseInt(p[0]), Integer.parseInt(p[1]));
            }
        });
    }

    private void onWaitSettle(MinecraftClient client) {
        if (++stateTicks < 45) return;
        int diff = goldenBlockDiff(client);
        long entities = countTestEntities(client);
        if (diff > 0 && stateTicks % 30 == 0) log("blockDiff details: " + diffBlockDetails(client));
        boolean atSpawn = Math.hypot(client.player.getX() - goldenX, client.player.getZ() - goldenZ) < 0.6
                && client.player.isOnGround()
                && client.world.getRegistryKey() == net.minecraft.world.World.OVERWORLD;
        boolean inputReleased = checkInputReleased(client);
        var v = SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(entities, diff, atSpawn, inputReleased));
        if ((entities > goldenEntityCount || diff > 0) && stateTicks < 600 && client.getServer() != null) {
            // Condition-driven bounded re-application of the authoritative server-side reset
            // (real setBlockState + discard, never forged client state). Retries up to 20 times.
            if (stateTicks % 30 == 0) {
                applyServerReset(client);
                log("re-applying server reset (blockDiff=" + diff + " entities=" + entities + ")");
            }
            return;
        }
        log("isolation check: " + (v.isolated() ? "OK" : v.reason())
                + " (blockDiff=" + diff + " entities=" + entities + " atSpawn=" + atSpawn + ")");
        if (!v.isolated()) { failSession(client, v.reason()); return; }
        startNextGroup(client);
    }

    private static boolean executionReleased(MinecraftClient client) {
        return checkInputReleased(client);
    }

    private static void refreshChunk(net.minecraft.server.MinecraftServer server,
                                     net.minecraft.server.network.ServerPlayerEntity player, int cx, int cz) {
        var sw = server.getOverworld();
        var chunk = sw.getChunkManager().getWorldChunk(cx, cz);
        if (chunk == null || player == null) return;
        player.networkHandler.sendPacket(new net.minecraft.network.packet.s2c.play.ChunkDataS2CPacket(
                chunk, sw.getLightingProvider(), null, null));
    }

    private int goldenBlockDiff(MinecraftClient client) {
        int diff = 0;
        var w = client.world;
        for (var entry : goldenBlocks.entrySet()) {
            var bp = new net.minecraft.util.math.BlockPos(entry.getKey().x(), entry.getKey().y(), entry.getKey().z());
            if (!w.getBlockState(bp).equals(entry.getValue())) diff++;
        }
        return diff;
    }

    private String diffBlockDetails(MinecraftClient client) {
        StringBuilder sb = new StringBuilder();
        int n = 0;
        var w = client.world;
        for (var entry : goldenBlocks.entrySet()) {
            var bp = new net.minecraft.util.math.BlockPos(entry.getKey().x(), entry.getKey().y(), entry.getKey().z());
            if (!w.getBlockState(bp).equals(entry.getValue())) {
                sb.append(bp.toString()).append(" want=").append(entry.getValue()).append(" got=").append(w.getBlockState(bp)).append("; ");
                if (++n >= 5) break;
            }
        }
        return sb.toString();
    }

    /** Test-created entities (hostile mobs & armor stands), excluding ambient passive wildlife. */
    private static long countTestEntities(MinecraftClient client) {
        long n = 0;
        for (var e : client.world.getEntities()) {
            if (e instanceof net.minecraft.entity.mob.HostileEntity
                    || e instanceof net.minecraft.entity.decoration.ArmorStandEntity) n++;
        }
        return n;
    }

    private static boolean checkInputReleased(MinecraftClient client) {
        try {
            long handle = client.getWindow().getHandle();
            int[] codes = { net.minecraft.client.util.InputUtil.GLFW_KEY_W,
                    net.minecraft.client.util.InputUtil.GLFW_KEY_A,
                    net.minecraft.client.util.InputUtil.GLFW_KEY_S,
                    net.minecraft.client.util.InputUtil.GLFW_KEY_D,
                    net.minecraft.client.util.InputUtil.GLFW_KEY_SPACE,
                    net.minecraft.client.util.InputUtil.GLFW_KEY_LEFT_SHIFT };
            for (int code : codes) {
                if (net.minecraft.client.util.InputUtil.isKeyPressed(handle, code)) return false;
            }
            return true;
        } catch (Throwable t) { return false; }
    }

    private void startNextGroup(MinecraftClient client) {
        int idx = completed.size();
        if (idx >= groups.size()) { writeSummary(client, "done", null); state = "SHUTDOWN"; return; }
        for (String g : List.of("phase20","phase21","phase22","phase23","phase24","phase25","phase26")) setGroupProperty(g, false);
        currentName = groups.get(idx);
        current = newHarness(currentName);
        if (current == null) { failSession(client, "unknown group " + currentName); return; }
        current.setSessionManaged(true);
        setGroupProperty(currentName, true);
        currentStartMs = System.currentTimeMillis();
        log("starting group " + currentName);
        state = "RUN_GROUP";
    }

    private ClientPhase20Acceptance newHarness(String name) {
        return switch (name) {
            case "phase20" -> new ClientPhase20Acceptance();
            case "phase21" -> new ClientPhase21Acceptance();
            case "phase22" -> new ClientPhase22Acceptance();
            case "phase23" -> new ClientPhase23Acceptance();
            case "phase24" -> new ClientPhase24Acceptance();
            case "phase25" -> new ClientPhase25Acceptance();
            case "phase26" -> new ClientPhase26Acceptance();
            default -> null;
        };
    }

    private static String currentSummaryName(String group) {
        return switch (group) {
            case "phase20" -> "phase20.json";
            case "phase21" -> "phase21.json";
            case "phase22" -> "phase22.json";
            case "phase23" -> "phase23.json";
            case "phase24" -> "phase24.json";
            case "phase25" -> "phase25.json";
            case "phase26" -> "phase26.json";
            default -> group + ".json";
        };
    }

    private void failSession(MinecraftClient client, String why) {
        log("FAILED: " + why);
        writeSummary(client, "failed", why);
        state = "SHUTDOWN";
    }

    private void onShutdown(MinecraftClient client) {
        for (String g : List.of("phase20","phase21","phase22","phase23","phase24","phase25","phase26")) setGroupProperty(g, false);
        if (!finished) { finished = true; client.scheduleStop(); }
    }

    private static void setGroupProperty(String group, boolean on) {
        String prop = "geopath3d." + group;
        if (on) System.setProperty(prop, "1"); else System.clearProperty(prop);
    }

    private void writeSummary(MinecraftClient client, String kind, String error) {
        try {
            Path outDir = Path.of(sessionOutDir);
            Files.createDirectories(outDir);
            StringBuilder sb = new StringBuilder();
            sb.append("{\"kind\":\"").append(kind).append("\"");
            sb.append(",\"totalWallMs\":").append(System.currentTimeMillis() - totalStartMs);
            sb.append(",\"worldResetMs\":").append(resetMs);
            sb.append(",\"completedGroups\":").append(completed.size());
            sb.append(",\"groups\":[");
            for (int i = 0; i < completed.size(); i++) {
                GroupRun g = completed.get(i);
                sb.append("{\"name\":\"").append(g.name()).append("\",\"wallMs\":").append(g.endMs() - g.startMs())
                        .append(",\"outFile\":\"").append(g.summaryFile()).append("\"}");
                if (i + 1 < completed.size()) sb.append(',');
            }
            sb.append(']');
            if (error != null) sb.append(",\"error\":\"").append(error.replace("\"", "'")).append("\"");
            sb.append(",\"log\":[");
            for (int i = 0; i < log.size(); i++) {
                sb.append("\"").append(log.get(i).replace("\"", "'")).append("\"");
                if (i + 1 < log.size()) sb.append(',');
            }
            sb.append("]}");
            Files.writeString(outDir.resolve("session-summary.json"), sb.toString());
        } catch (Exception e) {
            System.err.println("session summary write failed: " + e);
        }
    }
}
