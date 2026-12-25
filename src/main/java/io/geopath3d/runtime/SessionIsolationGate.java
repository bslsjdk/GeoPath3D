package io.geopath3d.runtime;

/**
 * PHASE-29: state-isolation and determinism checks for client session reuse.
 *
 * Pure logic (Minecraft-free, unit-tested):
 *  - Before a scenario group starts inside a reused client, the world must be restored from
 *    the pristine template and verified to have no leftover scenario entities or blocks.
 *  - Comparing two independent runs of the same group: determinism check on pass/fail and
 *    scenario identities (timing may vary, verdicts must be consistent).
 */
public final class SessionIsolationGate {
    private SessionIsolationGate() { }

    public record WorldSnapshotFacts(long trackedHostileEntities, int leftoverTestBlocks,
                                     boolean playerAtExpectedSpawn, boolean inputReleased) {}

    public record Verdict(boolean isolated, String reason) {
        public static Verdict pass() { return new Verdict(true, null); }
        public static Verdict fail(String r) { return new Verdict(false, r); }
    }

    /** Gate checked AFTER restoring the world from the template and re-entering it. */
    public static Verdict checkRestoredWorld(WorldSnapshotFacts facts) {
        if (facts == null) return Verdict.fail("no world facts");
        if (!facts.playerAtExpectedSpawn()) return Verdict.fail("player not at template spawn after restore");
        if (facts.leftoverTestBlocks() != 0)
            return Verdict.fail("found " + facts.leftoverTestBlocks() + " leftover test blocks from previous group");
        if (facts.trackedHostileEntities() != 0)
            return Verdict.fail("found " + facts.trackedHostileEntities() + " leftover hostile entities");
        if (!facts.inputReleased()) return Verdict.fail("input controls not released between groups");
        return Verdict.pass();
    }

    /**
     * Determinism contract for repeating the same scenario group:
     * the sequence of (scenario name, passed) pairs must be identical across runs.
     * (Elapsed ticks are NOT part of determinism — wall-clock timing legitimately varies.)
     */
    public static Verdict checkDeterministicResults(java.util.List<String> runA,
                                                    java.util.List<String> runB) {
        if (runA == null || runB == null) return Verdict.fail("null result list");
        if (runA.isEmpty()) return Verdict.fail("empty result list");
        if (runA.size() != runB.size())
            return Verdict.fail("scenario count differs: " + runA.size() + " vs " + runB.size());
        for (int i = 0; i < runA.size(); i++) {
            if (!runA.get(i).equals(runB.get(i))) {
                return Verdict.fail("scenario #" + i + " verdict differs: " + runA.get(i) + " vs " + runB.get(i));
            }
        }
        return Verdict.pass();
    }
}
