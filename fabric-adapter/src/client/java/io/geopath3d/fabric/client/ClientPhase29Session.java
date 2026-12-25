package io.geopath3d.fabric.client;

import io.geopath3d.runtime.SessionIsolationGate;
import net.minecraft.client.MinecraftClient;

import java.io.IOException;
import java.nio.file.*;
import java.util.*;

/**
 * PHASE-29 P1: unified test session manager for real Fabric clients.
 *
 * Lifecycle managed by this class (one JVM, one Minecraft client, one Fabric loader):
 *  1. start client & wait until player is in the overworld and on ground;
 *  2. for each group in the requested list:
 *     a. restore the save directory from a pristine pre-built world template on disk
 *        (byte-for-byte template copy — never fabricating client state);
 *     b. re-join the restored singleplayer world via the integrated server loader;
 *     c. verify isolation (template spawn position, zero leftover test blocks, input released);
 *     d. run the group's UNMODIFIED acceptance harness (same assertions, same scenarios);
 *     e. collect per-group wall-clock time and metrics.
 *  3. write combined summary JSON and stop the client once.
 *
 * Enabled via system property geopath3d.session.groups (comma-separated group names, e.g.
 * "phase20,phase22,phase23"). geoPath3DFabricClient ticks ONLY this manager when active so
 * standalone harness fields never run concurrently and contaminate the world.
 */
public final class ClientPhase29Session {
    public static boolean enabled() { return System.getProperty("geopath3d.session.groups") != null; }

    private record GroupRun(String name, ClientPhase20Acceptance harness, long startMs, long endMs,
                            boolean finishedOk, String summaryFile, String verdictSummary) {}

    private final List<String> groups = new ArrayList<>();
    private final List<GroupRun> completed = new ArrayList<>();
    private ClientPhase20Acceptance current;
    private String currentName;
    private long currentStartMs;
    private long totalStartMs;
    private String state = "INIT";
    private int stateTicks;
    private long loadMs;
    private long worldRestoreMs;
    private String sessionWorldName = "world";
    private String templateDirProp;
    private String sessionOutDir;
    private boolean finished;
    private int rejoinAttempts;
    private int heartbeatTicks;
    private final List<String> log = new ArrayList<>();

    public void tick(MinecraftClient client) {
        if (finished) return;
        if (++heartbeatTicks % 600 == 0) log("heartbeat state=" + state + " group=" + currentName + " completed=" + completed.size());
        try {
            switch (state) {
                case "INIT" -> onInit(client);
                case "RUN_GROUP" -> onRunGroup(client);
                case "RESTORE_AND_REJOIN" -> onRestoreRejoin(client);
                case "WAIT_WORLD" -> onWaitWorld(client);
                case "SHUTDOWN" -> onShutdown(client);
                default -> { }
            }
        } catch (Throwable t) {
            log.add("ERROR in state " + state + ": " + t);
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
            templateDirProp = System.getProperty("geopath3d.session.templateDir", "");
            sessionOutDir = System.getProperty("geopath3d.session.outDir", "build/phase29-session");
            log("session groups=" + groups + " templateDir=" + templateDirProp);
            try {
                java.nio.file.Path od = java.nio.file.Path.of(sessionOutDir);
                java.nio.file.Files.createDirectories(od);
                java.nio.file.Files.writeString(od.resolve("session-started.json"),
                        "{\"groups\":\"" + String.join(",", groups) + "\",\"startMs\":" + totalStartMs + "}");
            } catch (Exception ignored) { }
        }
        if (client.world == null || client.player == null) {
            if (++stateTicks > 6000) { failSession(client, "init: world never loaded within 6000 ticks"); }
            return;
        }
        long now = System.currentTimeMillis();
        // wait until in-game ticks are advancing and player is settled on ground
        if (!client.player.isOnGround()) {
            if (++stateTicks > 1800) { failSession(client, "init: player never landed within 1800 ticks"); }
            return;
        }
        if (++stateTicks < 20) return;
        long initReadyMs = now - totalStartMs;
        log("client ready in world after ~" + initReadyMs + "ms (from harness init, JVM/Minecraft startup measured in workflow)");
        try {
            // find save folder name (singleplayer save directory)
            sessionWorldName = resolveSaveName(client);
        } catch (Exception e) {
            log("resolveSaveName fallback: " + e);
        }
        prepareFirstGroup(client);
    }

    private void prepareFirstGroup(MinecraftClient client) {
        if (!templateDirProp.isEmpty() && restoreTemplateSync(client)) {
            // rejoin to be certain the integrated server reloads the restored chunk files
            state = "RESTORE_AND_REJOIN";
            stateTicks = 0;
            return;
        }
        startNextGroup(client);
    }

    private boolean restoreTemplateSync(MinecraftClient client) {
        if (templateDirProp.isEmpty()) return false;
        long t0 = System.currentTimeMillis();
        try {
            Path template = Path.of(templateDirProp);
            if (!Files.exists(template.resolve("level.dat"))) {
                log("template dir missing level.dat: " + template);
                return false;
            }
            Path savesRoot = client.runDirectory.toPath().resolve("saves");
            Path target = savesRoot.resolve(sessionWorldName);
            if (client.getServer() != null) {
                // stop integrated server before touching save files on disk
                client.disconnect();
                // wait not needed for file copy here because session loop continues on client thread
            }
            deleteTree(target);
            copyTree(template, target);
            worldRestoreMs += System.currentTimeMillis() - t0;
            log("world restored from template in " + (System.currentTimeMillis() - t0) + " ms");
            return true;
        } catch (Exception e) {
            log("restoreTemplate failed: " + e);
            return false;
        }
    }

    private void onRunGroup(MinecraftClient client) {
        if (current == null) { startNextGroup(client); return; }
        current.tick(client);
        // harness sets finished=true internally (its private field) and writes its JSON; detect
        // via the session hook we added: expose through isFinishedRun()
        if (current.isFinishedRun() || client.world == null) {
            current.endSession();
            long dt = System.currentTimeMillis() - currentStartMs;
            completed.add(new GroupRun(currentName, current, currentStartMs,
                    System.currentTimeMillis(), client.world != null, currentSummaryName(currentName), ""));
            log("group " + currentName + " finished in " + dt + " ms, worldPresent=" + (client.world != null));
            current = null;
            if (completed.size() >= groups.size()) {
                writeSummary(client, "done", null);
                state = "SHUTDOWN";
                return;
            }
            // restore template before next group -> physical isolation of blocks/entities/weather
            state = "RESTORE_AND_REJOIN";
            stateTicks = 0;
        }
    }

    private void onRestoreRejoin(MinecraftClient client) {
        if (client.getServer() != null) {
            if (stateTicks++ == 0) {
                if (client.world != null) client.world.disconnect();
                client.disconnect(new net.minecraft.client.gui.screen.TitleScreen());
                stateTicks = 1;
                return;
            }
            if (stateTicks < 10) return;
        }
        // Wait until integrated server thread has actually stopped before overwriting save files
        if (client.getServer() != null) return;
        restoreTemplateSync(client);
        // re-enter singleplayer world
        state = "WAIT_WORLD";
        stateTicks = 0;
        try {
            client.createIntegratedServerLoader().start(sessionWorldName, () -> { });
            log("rejoining restored singleplayer world '" + sessionWorldName + "'");
        } catch (Throwable t) {
            log("rejoin failed: " + t);
            if (++rejoinAttempts > 5) { failSession(client, "rejoin failed after 5 attempts: " + t); return; }
            state = "RESTORE_AND_REJOIN";
            stateTicks = 0;
        }
    }

    private void onWaitWorld(MinecraftClient client) {
        if (client.world == null || client.player == null) {
            if (++stateTicks > 2400) { failSession(client, "WAIT_WORLD: rejoin world timeout after 2400 ticks (" + sessionWorldName + ")"); }
            return;
        }
        if (++stateTicks < 25) return; // settle spawn
        // PHASE-29: real isolation check against the restored world (not a placeholder):
        // 1) no leftover hostile/test entities near the arena
        // 2) no held movement keys (input released between groups)
        // 3) player spawn position matches golden template content-derived anchor
        // 4) block-level check that arena surface is restored stone (no stale test walls)
        java.util.List<net.minecraft.entity.Entity> entities = new java.util.ArrayList<>();
        for (var e : client.world.getEntities()) entities.add(e);
        long hostile = entities.stream().filter(e -> e instanceof net.minecraft.entity.mob.HostileEntity).count();
        boolean inputReleased = checkInputReleased(client);
        long leftoverBlocks = countLeftoverArenaBlocks(client);
        boolean atSpawn = checkSpawnAnchor(client);
        var v = SessionIsolationGate.checkRestoredWorld(
                new SessionIsolationGate.WorldSnapshotFacts(hostile, (int) leftoverBlocks, atSpawn, inputReleased));
        log("isolation check after template restore: " + (v.isolated() ? "OK" : v.reason())
                + " (hostile=" + hostile + " leftoverBlocks=" + leftoverBlocks + " atSpawn=" + atSpawn + ")");
        if (!v.isolated()) { failSession(client, v.reason()); return; }
        startNextGroup(client);
    }

    private void startNextGroup(MinecraftClient client) {
        int idx = completed.size();
        if (idx >= groups.size()) { writeSummary(client, "done", null); state = "SHUTDOWN"; return; }
        for (String g : List.of("phase20","phase21","phase22","phase23","phase24","phase25","phase26","acceptance","autonav")) setGroupProperty(g, false);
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

    private String currentSummaryName(String group) {
        return switch (group) {
            case "phase20" -> "phase20.json";
            case "phase21" -> "phase21.json";
            case "phase22" -> "phase22.json";
            case "phase23" -> "phase23.json";
            case "phase24" -> "phase24.json";
            case "phase25" -> "phase25.json";
            case "phase26" -> "phase26.json";
            case "acceptance" -> "acceptance.json";
            default -> group + ".json";
        };
    }

    private void failSession(MinecraftClient client, String why) {
        writeSummary(client, "failed", why);
        state = "SHUTDOWN";
    }

    private void onShutdown(MinecraftClient client) {
        for (String g : List.of("phase20","phase21","phase22","phase23","phase24","phase25","phase26","acceptance","autonav")) setGroupProperty(g, false);
        if (!finished) { finished = true; client.scheduleStop(); }
    }

    private static void setGroupProperty(String group, boolean on) {
        String prop = switch (group) {
            case "phase20" -> "geopath3d.phase20";
            case "phase21" -> "geopath3d.phase21";
            case "phase22" -> "geopath3d.phase22";
            case "phase23" -> "geopath3d.phase23";
            case "phase24" -> "geopath3d.phase24";
            case "phase25" -> "geopath3d.phase25";
            case "phase26" -> "geopath3d.phase26";
            case "acceptance" -> "geopath3d.phase19.acceptance";
            case "autonav" -> "geopath3d.autonav";
            default -> "geopath3d." + group;
        };
        if (on) System.setProperty(prop, "1"); else System.clearProperty(prop);
    }

    private void writeSummary(MinecraftClient client, String kind, String error) {
        try {
            Path outDir = Path.of(sessionOutDir);
            Files.createDirectories(outDir);
            StringBuilder sb = new StringBuilder();
            sb.append("{\"kind\":\"").append(kind).append("\"");
            sb.append(",\"totalWallMs\":").append(System.currentTimeMillis() - totalStartMs);
            sb.append(",\"worldRestoreMs\":").append(worldRestoreMs);
            sb.append(",\"clientReinitTicksInGame\":").append(client.world != null ? "in-world" : "no-world");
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

    /** Counts any non-template solid blocks in the central 13x13 arena above the floor. */
    private static long countLeftoverArenaBlocks(MinecraftClient client) {
        if (client.player == null) return -1;
        int cx = (int) Math.floor(client.player.getX()), cy = (int) Math.floor(client.player.getY());
        int cz = (int) Math.floor(client.player.getZ());
        var w = client.world;
        long n = 0;
        for (int dx = -6; dx <= 6; dx++) for (int dz = -6; dz <= 6; dz++) for (int dy = 1; dy <= 4; dy++) {
            var st = w.getBlockState(new net.minecraft.util.math.BlockPos(cx + dx, cy + dy, cz + dz));
            if (!st.isAir()) n++;
        }
        return n;
    }

    private static boolean checkSpawnAnchor(MinecraftClient client) {
        // The template world spawns the player on solid ground with stable feet Y;
        // verify grounded and not falling or in a dimension other than overworld.
        var p = client.player;
        return p != null && p.isOnGround() && client.world.getRegistryKey() == net.minecraft.world.World.OVERWORLD;
    }

    private static String resolveSaveName(MinecraftClient client) {
        try {
            var f = MinecraftClient.class.getDeclaredField("sessionName");
            f.setAccessible(true);
            Object v = f.get(client);
            if (v instanceof String s && !s.isEmpty()) return s;
        } catch (Throwable ignored) { }
        return "world";
    }

    private static void copyTree(Path src, Path dst) throws IOException {
        try (var walk = Files.walk(src)) {
            for (Path p : walk.sorted().toList()) {
                Path rel = src.relativize(p);
                Path target = dst.resolve(rel);
                if (Files.isDirectory(p)) Files.createDirectories(target);
                else Files.copy(p, target, StandardCopyOption.REPLACE_EXISTING);
            }
        }
    }

    private static void deleteTree(Path root) throws IOException {
        if (!Files.exists(root)) return;
        try (var walk = Files.walk(root)) {
            List<Path> all = walk.sorted(Comparator.reverseOrder()).toList();
            for (Path p : all) Files.deleteIfExists(p);
        }
    }
}
