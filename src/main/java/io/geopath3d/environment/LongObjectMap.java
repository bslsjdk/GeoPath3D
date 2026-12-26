package io.geopath3d.environment;

/**
 * PHASE-35: tiny immutable long-keyed map used by hot read paths (snapshot object lookup,
 * surface property lookup). The JDK Map<Long, V> boxes the key on every get, which showed up
 * as tens of millions of Long allocations per dynamic planning request. Open addressing with
 * a power-of-two table; null values mark empty slots, so values must be non-null.
 */
final class LongObjectMap<V> {
    private final long[] keys;
    private final Object[] values;
    private final int mask;

    LongObjectMap(java.util.Map<Long, V> source) {
        int cap = 8;
        int need = (int) Math.ceil(source.size() / 0.6);
        while (cap < need) cap <<= 1;
        keys = new long[cap];
        values = new Object[cap];
        mask = cap - 1;
        for (java.util.Map.Entry<Long, V> e : source.entrySet()) {
            if (e.getKey() == null || e.getValue() == null) continue;
            put(e.getKey(), e.getValue());
        }
    }

    private void put(long key, V value) {
        int i = index(key);
        while (values[i] != null) {
            if (keys[i] == key) { values[i] = value; return; }
            i = (i + 1) & mask;
        }
        keys[i] = key;
        values[i] = value;
    }

    private int index(long key) {
        long h = key * 0x9E3779B97F4A7C15L;
        h ^= (h >>> 32);
        return (int) h & mask;
    }

    @SuppressWarnings("unchecked")
    V get(long key) {
        int i = index(key);
        while (true) {
            Object v = values[i];
            if (v == null) return null;
            if (keys[i] == key) return (V) v;
            i = (i + 1) & mask;
        }
    }
}
