#!/usr/bin/env bash
# Build + run the external consumer using ONLY the published GeoPath3D jar on the classpath.
# Usage: examples/extension-consumer/run.sh <path-to-geopath3d.jar>
set -euo pipefail
JAR="${1:?usage: run.sh <path-to-geopath3d.jar>}"
ROOT="$(cd "$(dirname "$0")" && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

# The consumer may import only public packages documented in docs/API.md / docs/EXTERNAL-CONSUMER-GUIDE.md.
python3 - "$ROOT/src" <<'PY'
import pathlib, re, sys
root = pathlib.Path(sys.argv[1])
allowed_prefixes = (
    "io.geopath3d.api.", "io.geopath3d.action.", "io.geopath3d.environment.",
    "io.geopath3d.geometry.", "io.geopath3d.math.", "io.geopath3d.movement.",
    "io.geopath3d.path.", "io.geopath3d.planning.", "io.geopath3d.validation.",
    "io.geopath3d.collision.",
)
allowed_exact = {
    "io.geopath3d.runtime.MinecraftPlayerProfiles", "io.geopath3d.runtime.PlayerState",
}
bad = []
imports = set()
for f in sorted(root.rglob("*.java")):
    for m in re.finditer(r"^import\s+(io\.geopath3d\.[A-Za-z0-9_.]+);", f.read_text(), re.M):
        name = m.group(1); imports.add(name)
        if not (name.startswith(allowed_prefixes) or name in allowed_exact):
            bad.append(f"{f}: {name}")
if bad:
    print("Consumer imports non-public GeoPath3D API:", *bad, sep="\n  ")
    sys.exit(1)
print("Consumer imports (public API only):", len(imports), "io.geopath3d classes")
PY

if command -v jdeps >/dev/null 2>&1; then
  DEPS="$(jdeps -s --ignore-missing-deps "$JAR")"
  echo "$DEPS"
  if echo "$DEPS" | grep -vE -- '-> (java|jdk)\.' | grep -q -- '->'; then
    echo "GeoPath3D jar has non-JDK dependencies (Minecraft/Fabric/loader must not appear):" >&2
    echo "$DEPS" >&2
    exit 1
  fi
fi

find "$ROOT/src" -name '*.java' > "$OUT/sources.txt"
javac -J-Xmx512m --release 21 -encoding UTF-8 -Xlint:all -Werror -cp "$JAR" -d "$OUT/classes" @"$OUT/sources.txt"
java -Xmx512m -cp "$JAR:$OUT/classes" com.example.geopath.consumer.ExternalConsumerMain
