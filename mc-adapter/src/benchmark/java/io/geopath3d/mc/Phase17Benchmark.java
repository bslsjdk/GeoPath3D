package io.geopath3d.mc;
import io.geopath3d.runtime.MinecraftNavigationLoop;
import io.geopath3d.runtime.PlayerState;

import io.geopath3d.collision.ContactPolicy;
import io.geopath3d.math.Vector3;
import io.geopath3d.movement.SupportModel;
import io.geopath3d.planning.PathResult;
import io.geopath3d.planning.SearchBudget;
import io.geopath3d.planning.SearchStatistics;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.SlabBlock;
import net.minecraft.world.level.block.StairBlock;
import net.minecraft.world.level.block.state.properties.SlabType;
import net.minecraft.core.Direction;

import java.io.PrintWriter;
import java.util.Arrays;

/**
 * PHASE-17 benchmark over real Minecraft 1.21.1 BlockState collision shapes.
 * Same scenarios/grid/player/budget as PHASE-16 for an honest before/after comparison, plus
 * full search statistics and support-surface statistics. Not a live Fabric client run.
 */
public final class Phase17Benchmark {
    static final int X0 = -16, Y0 = 0, Z0 = -16, X1 = 47, Y1 = 6, Z1 = 15;
    static final double GRID = 0.5;
    static final SearchBudget BUDGET = SearchBudget.of(60_000_000_000L, 6_000_000, 120_000_000, 6_000_000, 6_000_000);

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
        if (kind == 1) {
            for (int z = -6; z <= 6; z++)
                for (int y = 1; y <= 3; y++) f.set(0, y, z, Blocks.STONE.defaultBlockState());
        } else if (kind == 2) {
            for (int x = 2; x <= 8; x++)
                f.set(x, 1, 0, Blocks.OAK_STAIRS.defaultBlockState().setValue(StairBlock.FACING, Direction.NORTH));
            for (int x = 2; x <= 8; x++)
                f.set(x, 0, 2, Blocks.STONE_SLAB.defaultBlockState().setValue(SlabBlock.TYPE, SlabType.BOTTOM));
        } else if (kind == 3) {
            for (int z = -4; z <= 4; z++) f.set(2, 1, z, Blocks.OAK_FENCE.defaultBlockState());
        }
        return f;
    }

    static final class Stats {
        long[] total = new long[1];
        int expanded, discovered, edges, collisionChecks, losChecks, frontierPeak;
        int supportBuilds, supportQueries, supportCandidates, indexQueries;
    }

    static Stats measure(String name, int kind, Vector3 start, Vector3 goal, int runs) {
        RealMinecraftWorldFixture f = world(kind);
        var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
        var player = PlayerState.ofMinecraftFeet(start.x(), start.y(), start.z(), 0.6, 1.8, true, false, false, false, false, false);
        // warmup
        loop.plan(player, goal, X0, Y0, Z0, X1, Y1, Z1, GRID, BUDGET);
        long[] total = new long[runs];
        Stats st = new Stats();
        int ok = 0;
        for (int i = 0; i < runs; i++) {
            SupportModel.resetStats();
            long t0 = System.nanoTime();
            var r = loop.plan(player, goal, X0, Y0, Z0, X1, Y1, Z1, GRID, BUDGET);
            total[i] = System.nanoTime() - t0;
            if (r.usable()) ok++;
            if (i == 0 && r.planning() != null) {
                SearchStatistics s = r.planning().statistics();
                st.expanded = s.expandedNodes(); st.discovered = s.discoveredNodes();
                st.edges = s.generatedEdges(); st.collisionChecks = s.collisionChecks();
                st.losChecks = s.losChecks(); st.frontierPeak = s.frontierPeak();
            }
            if (i == 0) {
                st.supportBuilds = SupportModel.surfaceListBuilds();
                st.supportQueries = SupportModel.supportQueries();
                st.supportCandidates = SupportModel.candidatesExamined();
                st.indexQueries = SupportModel.indexQueries();
            }
        }
        System.out.printf("%s runs=%d ok=%d p50=%.1f p95=%.1f p99=%.1f expanded=%d discovered=%d edges=%d checks=%d los=%d peak=%d supportBuilds=%d supportQ=%d supportCand=%d idxQ=%d%n",
                name, runs, ok, pct(total, 0.5), pct(total, 0.95), pct(total, 0.99),
                st.expanded, st.discovered, st.edges, st.collisionChecks, st.losChecks, st.frontierPeak,
                st.supportBuilds, st.supportQueries, st.supportCandidates, st.indexQueries);
        return st;
    }

    public static void main(String[] args) throws Exception {
        String dir = args.length > 0 ? args[0] : "reports/benchmark/phase17";
        StringBuilder sb = new StringBuilder(
                "scenario,runs,usable,p50_ms,p95_ms,p99_ms,expanded,discovered,edges,collisionChecks,losChecks,frontierPeak,supportBuilds,supportQueries,supportCandidates,indexQueries\n");
        int runs = 15;
        String[] names = {"flat_open", "wall_detour", "stairs_slabs", "fence_line"};
        int[] kinds = {0, 1, 2, 3};
        Vector3[] starts = {
                new Vector3(0.5, 1.0, 0.5), new Vector3(-8.5, 1.0, 0.5),
                new Vector3(0.5, 1.0, 0.5), new Vector3(-4.5, 1.0, 0.5)};
        Vector3[] goals = {
                new Vector3(24.5, 1.0, 0.5), new Vector3(8.5, 1.0, 0.5),
                new Vector3(12.5, 1.0, 0.5), new Vector3(8.5, 1.0, 0.5)};
        for (int i = 0; i < names.length; i++) {
            // measure and capture stats for the CSV row (re-run the same scenario for stats)
            RealMinecraftWorldFixture f = world(kinds[i]);
            var loop = new MinecraftNavigationLoop(f, ContactPolicy.ALLOW_TOUCHING);
            var player = PlayerState.ofMinecraftFeet(starts[i].x(), starts[i].y(), starts[i].z(), 0.6, 1.8, true, false, false, false, false, false);
            loop.plan(player, goals[i], X0, Y0, Z0, X1, Y1, Z1, GRID, BUDGET);
            long[] total = new long[runs];
            int ok = 0;
            SearchStatistics first = null;
            int supportBuilds = 0, supportQueries = 0, supportCandidates = 0, indexQueries = 0;
            for (int r = 0; r < runs; r++) {
                SupportModel.resetStats();
                long t0 = System.nanoTime();
                var res = loop.plan(player, goals[i], X0, Y0, Z0, X1, Y1, Z1, GRID, BUDGET);
                total[r] = System.nanoTime() - t0;
                if (res.usable()) ok++;
                if (first == null && res.planning() != null) first = res.planning().statistics();
                if (r == 0) {
                    supportBuilds = SupportModel.surfaceListBuilds();
                    supportQueries = SupportModel.supportQueries();
                    supportCandidates = SupportModel.candidatesExamined();
                    indexQueries = SupportModel.indexQueries();
                }
            }
            sb.append(String.format("%s,%d,%d,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d%n",
                    names[i], runs, ok, pct(total, 0.5), pct(total, 0.95), pct(total, 0.99),
                    first == null ? 0 : first.expandedNodes(), first == null ? 0 : first.discoveredNodes(),
                    first == null ? 0 : first.generatedEdges(), first == null ? 0 : first.collisionChecks(),
                    first == null ? 0 : first.losChecks(), first == null ? 0 : first.frontierPeak(),
                    supportBuilds, supportQueries, supportCandidates, indexQueries));
        }
        try (PrintWriter w = new PrintWriter(dir + "/results.csv")) { w.print(sb); }
        System.out.print(sb);
    }
}
