package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftNavigationLoop;
import io.geopath3d.runtime.PlayerState;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.planning.PathStatus;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.SlabBlock;
import net.minecraft.world.level.block.StairBlock;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.block.state.properties.SlabType;
import net.minecraft.core.Direction;

import java.io.PrintWriter;
import java.util.Arrays;

/**
 * PHASE-16 benchmark over REAL Minecraft BlockState collision shapes (server 1.21.1 mojmap).
 * No live Fabric client was run on this machine: the world is assembled from real
 * BlockState.getCollisionShape data, with chunk load state explicit. Timings measure the
 * navigation pipeline (snapshot, incremental update, A* search, validation, total).
 */
public final class Phase16Benchmark {
    static final int X0 = -16, Y0 = 0, Z0 = -16, X1 = 47, Y1 = 6, Z1 = 15; // 4 chunks x 2 chunks = 64x32 columns
    static final double GRID = 0.5;

    static double pct(long[] ns, double p) {
        long[] c = ns.clone(); Arrays.sort(c);
        return c[(int) Math.min(c.length - 1, Math.round(p * (c.length - 1)))] / 1e6;
    }

    static RealMinecraftWorldFixture world(int kind) {
        RealMinecraftWorldFixture f = new RealMinecraftWorldFixture();
        f.loadRegion(X0, Z0, X1, Z1);
        for (int x = X0; x <= X1; x++)
            for (int z = Z0; z <= Z1; z++)
                f.set(x, 0, z, Blocks.STONE.defaultBlockState());
        if (kind == 1) { // wall detour
            for (int z = -6; z <= 6; z++)
                for (int y = 1; y <= 3; y++) f.set(0, y, z, Blocks.STONE.defaultBlockState());
        } else if (kind == 2) { // stairs + slabs
            for (int x = 2; x <= 8; x++)
                f.set(x, 1, 0, Blocks.OAK_STAIRS.defaultBlockState().setValue(StairBlock.FACING, Direction.NORTH));
            for (int x = 2; x <= 8; x++)
                f.set(x, 0, 2, Blocks.STONE_SLAB.defaultBlockState().setValue(SlabBlock.TYPE, SlabType.BOTTOM));
        } else if (kind == 3) { // fence line
            for (int z = -4; z <= 4; z++) f.set(2, 1, z, Blocks.OAK_FENCE.defaultBlockState());
        }
        return f;
    }

    static String run(String name, int kind, Vector3 start, Vector3 goal, boolean incremental) {
        RealMinecraftWorldFixture f = world(kind);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var player = PlayerState.ofMinecraftFeet(start.x(), start.y(), start.z(), 0.6, 1.8, true, false, false, false, false, false);
        SearchBudget budget = SearchBudget.of(60_000_000_000L, 6_000_000, 120_000_000, 6_000_000, 6_000_000);
        // warmup
        loop.plan(player, goal, X0, Y0, Z0, X1, Y1, Z1, GRID, budget);
        int N = incremental ? 40 : 15;
        long[] snap = new long[N], total = new long[N];
        int ok = 0;
        for (int i = 0; i < N; i++) {
            if (incremental) {
                // one block change per iteration, then incremental rebuild
                f.set(5, 1 + (i % 2), 5, (i % 2 == 0) ? Blocks.STONE.defaultBlockState() : Blocks.AIR.defaultBlockState());
                loop.provider().markDirty(5, 5);
            }
            long t0 = System.nanoTime();
            var r = loop.plan(player, goal, X0, Y0, Z0, X1, Y1, Z1, GRID, budget);
            total[i] = System.nanoTime() - t0;
            if (r.usable()) ok++;
        }
        long[] search = new long[N];
        for (int i = 0; i < N; i++) search[i] = total[i];
        return String.format("%s,%d,%d,%.3f,%.3f,%.3f,%.3f,%d%n", name, N, ok,
                pct(total, 0.5), pct(total, 0.95), pct(total, 0.99), pct(total, 0.5), ok * 100 / N);
    }

    public static void main(String[] args) throws Exception {
        String out = args.length > 0 ? args[0] : "reports/benchmark/phase16/results.csv";
        StringBuilder sb = new StringBuilder("scenario,runs,usable,p50_ms,p95_ms,p99_ms,p50_ms_dup,usable_pct\n");
        // Detailed stage breakdown for one scenario
        RealMinecraftWorldFixture f = world(0);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var player = PlayerState.ofMinecraftFeet(0.5, 1.0, 0.5, 0.6, 1.8, true, false, false, false, false, false);
        SearchBudget budget = SearchBudget.of(60_000_000_000L, 6_000_000, 120_000_000, 6_000_000, 6_000_000);
        loop.plan(player, new Vector3(24.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID, budget);
        int N = 40;
        long[] snapT = new long[N], searchT = new long[N], totalT = new long[N];
        for (int i = 0; i < N; i++) {
            long a = System.nanoTime();
            var snap = loop.provider().build(X0, Y0, Z0, X1, Y1, Z1);
            long b = System.nanoTime();
            snapT[i] = b - a;
            long c = System.nanoTime();
            var r = loop.plan(player, new Vector3(24.5, 1.0, 0.5), X0, Y0, Z0, X1, Y1, Z1, GRID, budget);
            long d = System.nanoTime();
            totalT[i] = d - c;
            searchT[i] = totalT[i] - snapT[i];
            if (!r.usable()) System.out.println("unusable: " + r.planning().status());
        }
        StringBuilder detail = new StringBuilder("stage,count,p50_ms,p95_ms,p99_ms\n");
        detail.append(String.format("snapshot_build,%d,%.3f,%.3f,%.3f%n", N, pct(snapT, 0.5), pct(snapT, 0.95), pct(snapT, 0.99)));
        detail.append(String.format("plan_incl_snapshot,%d,%.3f,%.3f,%.3f%n", N, pct(totalT, 0.5), pct(totalT, 0.95), pct(totalT, 0.99)));
        detail.append(String.format("search_plus_validate,%d,%.3f,%.3f,%.3f%n", N, pct(searchT, 0.5), pct(searchT, 0.95), pct(searchT, 0.99)));
        System.out.print(detail);
        try (PrintWriter w = new PrintWriter(out.replace("results.csv", "stages.csv"))) { w.print(detail); }
        // incremental block update: one block change + snapshot rebuild
        long[] incT = new long[200];
        for (int i = 0; i < 100; i++) {
            f.set(5, 1 + (i % 2), 5, (i % 2 == 0) ? Blocks.STONE.defaultBlockState() : Blocks.AIR.defaultBlockState());
            loop.provider().markDirty(5, 5);
            long a = System.nanoTime();
            loop.provider().build(X0, Y0, Z0, X1, Y1, Z1);
            incT[i] = System.nanoTime() - a;
        }
        String inc = String.format("incremental_block_update,100,%.3f,%.3f,%.3f%n",
                pct(incT, 0.5), pct(incT, 0.95), pct(incT, 0.99));
        System.out.print(inc);
        try (PrintWriter w = new PrintWriter(out.replace("results.csv", "incremental.csv"))) { w.print("stage,count,p50_ms,p95_ms,p99_ms\n" + inc); }
        sb.append(run("flat_open", 0, new Vector3(0.5, 1.0, 0.5), new Vector3(24.5, 1.0, 0.5), false));
        sb.append(run("wall_detour", 1, new Vector3(-8.5, 1.0, 0.5), new Vector3(8.5, 1.0, 0.5), false));
        sb.append(run("stairs_slabs", 2, new Vector3(0.5, 1.0, 0.5), new Vector3(12.5, 1.0, 0.5), false));
        sb.append(run("fence_line", 3, new Vector3(-4.5, 1.0, 0.5), new Vector3(8.5, 1.0, 0.5), false));
        sb.append(run("incremental_plan", 0, new Vector3(0.5, 1.0, 0.5), new Vector3(24.5, 1.0, 0.5), true));
        try (PrintWriter w = new PrintWriter(out)) { w.print(sb); }
        System.out.print(sb);
    }
}
