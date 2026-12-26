package io.geopath3d.runtime;

import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicLong;

/**
 * PHASE-23: replanning transaction with monotonic generation ids and snapshot version
 * consistency (R_start == R_publish). Only the current generation's result may be committed;
 * a late result from an older generation is always rejected, even if it computed successfully.
 */
public final class ReplanTransaction {
    public record Token(long generation, RegionVersion startVersion, List<ChunkKey> chunks) {}
    public record PublishResult(boolean accepted, ReplanFailureReason failure, String detail) {
        public static PublishResult ok() { return new PublishResult(true, null, ""); }
        public static PublishResult reject(ReplanFailureReason f, String d) { return new PublishResult(false, f, d); }
    }

    private final AtomicLong generation = new AtomicLong();

    /** Starts a new generation; every older in-flight result becomes invalid. */
    public long begin() { return generation.incrementAndGet(); }
    public long current() { return generation.get(); }
    public boolean isCurrent(long gen) { return gen == generation.get() && gen > 0; }
    /** Invalidates all in-flight results without starting a new one (stop/takeover/world change). */
    public void invalidate() { generation.incrementAndGet(); }

    /**
     * Starts a transaction token for a generation. The caller captures R_start (the live region
     * version) before planning; the token is only valid while its generation stays current.
     */
    public Token start(long gen, RegionVersion version, List<ChunkKey> chunks) {
        if (version == null) throw new IllegalArgumentException("start version required");
        if (chunks == null) chunks = List.of();
        return new Token(gen, version, List.copyOf(chunks));
    }

    /**
     * Verifies a result before publication: the generation must still be current AND the live
     * region version must equal the start version (R_start == R_publish), scoped to the chunks
     * that actually participated. Unreliable versions are rejected.
     */
    public PublishResult verifyPublish(Token token, RegionVersion live) {
        return verifyPublish(token, live, token == null ? List.of() : token.chunks());
    }

    /**
     * Same check scoped to an explicit chunk set (e.g. the chunks the planned path actually
     * crosses). A change elsewhere in the collected region does not reject the plan, but any
     * change inside the scope does.
     */
    public PublishResult verifyPublish(Token token, RegionVersion live, List<ChunkKey> scope) {
        if (token == null) return PublishResult.reject(ReplanFailureReason.SNAPSHOT_CHANGED_DURING_PLANNING, "no token");
        if (!isCurrent(token.generation()))
            return PublishResult.reject(ReplanFailureReason.PLAN_INVALID_AFTER_REVALIDATION,
                    "generation " + token.generation() + " is no longer current (current " + generation.get() + ")");
        if (live == null)
            return PublishResult.reject(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "live region version unavailable");
        if (!live.reliable() || !token.startVersion().reliable())
            return PublishResult.reject(ReplanFailureReason.WORLD_VERSION_UNRELIABLE, "chunk versions unreliable");
        RegionVersion start = token.startVersion();
        RegionVersion current = live;
        List<ChunkKey> keys = scope == null || scope.isEmpty() ? token.chunks() : scope;
        // PHASE-36: RegionVersion.subset silently omits missing keys, so a path chunk absent from
        // both the start token and the live token used to pass the subset comparison. Every
        // scoped chunk must be present on BOTH sides; a missing chunk is never "unchanged".
        for (ChunkKey k : keys) {
            if (k == null) continue;
            if (!token.startVersion().chunks().containsKey(k))
                return PublishResult.reject(ReplanFailureReason.CHUNK_VERSION_UNRELIABLE,
                        "start token does not cover planned path chunk " + k);
            if (!live.chunks().containsKey(k))
                return PublishResult.reject(ReplanFailureReason.CHUNK_UNLOADED,
                        "live token is missing planned path chunk " + k);
        }
        if (!keys.isEmpty()) {
            start = start.subset(keys);
            current = current.subset(keys);
        }
        if (!start.matches(current)) {
            // PHASE-33 diagnostic: name the chunks whose version/lifecycle changed, so a real
            // client failure can be traced to the world update that invalidated the plan.
            StringBuilder diff = new StringBuilder();
            for (Map.Entry<ChunkKey, RegionVersion.ChunkRecord> e : start.chunks().entrySet()) {
                RegionVersion.ChunkRecord a = e.getValue();
                RegionVersion.ChunkRecord b = current.chunks().get(e.getKey());
                if (b == null) {
                    diff.append(' ').append(e.getKey()).append(":gone");
                } else if (a.version() != b.version() || a.lifecycle() != b.lifecycle()
                        || a.state() != b.state()) {
                    diff.append(' ').append(e.getKey()).append(":[v").append(a.version()).append('>')
                            .append(b.version()).append(",l").append(a.lifecycle()).append('>')
                            .append(b.lifecycle()).append(",s").append(a.state()).append('>')
                            .append(b.state()).append(']');
                }
            }
            return PublishResult.reject(ReplanFailureReason.SNAPSHOT_CHANGED_DURING_PLANNING,
                    "region version changed during planning (R_start != R_publish)" + diff);
        }
        return PublishResult.ok();
    }
}
