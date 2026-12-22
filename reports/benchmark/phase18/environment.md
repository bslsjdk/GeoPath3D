# Phase 18 benchmark environment

## Local (design/compile validation only; NOT a game client)

- host: Android/proot Ubuntu 24.04 (aarch64), 8 cores
- JDK: OpenJDK 21 (`/usr/lib/jvm/java-21-openjdk-arm64`)
- compiler: `javac -Xmx512m` (per workspace memory rule)
- purpose: compile + unit/integration tests of the Minecraft-free runtime layer; NOT in-game performance
- note: this host has no LWJGL natives and no Minecraft client assets, so the live Fabric client
  cannot be launched here. Real in-client numbers only come from the CI `fabric-client-selftest`
  job (if it succeeds); otherwise this phase reports "not measured in a real client".

## CI real client (if the job succeeds)

- runner: GitHub Actions ubuntu-latest
- display: Xvfb 1280x720x24, Mesa software GL (`LIBGL_ALWAYS_SOFTWARE=1`)
- Minecraft: 1.21.1, Yarn 1.21.1+build.3, Fabric Loader 0.18.4, Fabric API 0.116.17+1.21.1
- render distance: 4 (region ±64 blocks around player, vertical ±8 around player feet)
- JVM: `-Xmx1g` via Loom runClient default unless overridden
- measured: per-slice collection time (client thread), snapshot build, support index build,
  background plan, independent validation, end-to-end, peak heap
