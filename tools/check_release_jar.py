#!/usr/bin/env python3
"""Validates a GeoPath3D release jar: protocol manifest, core classes, sources jar."""
import os
import re
import sys
import zipfile

REQUIRED = [
    "io/geopath3d/api/GeoPath3D.class",
    "io/geopath3d/api/ProtocolVersion.class",
    "io/geopath3d/runtime/WorldStateSource.class",
    "io/geopath3d/runtime/NavigationExecutionController.class",
    "io/geopath3d/runtime/RecoverySession.class",
]


def fail(msg):
    print(f"FAIL: {msg}")
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        fail("usage: check_release_jar.py <jar> <sources.jar>")
    jar, sources = sys.argv[1], sys.argv[2]
    try:
        z = zipfile.ZipFile(jar)
        s = zipfile.ZipFile(sources)
    except Exception as exc:  # noqa: BLE001
        fail(f"cannot open archives: {exc}")
    names = set(z.namelist())
    for cls in REQUIRED:
        if cls not in names:
            fail(f"missing class {cls}")
    manifest = z.read("META-INF/MANIFEST.MF").decode("utf-8", "replace")
    attrs = {}
    for line in manifest.splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            attrs[k.strip()] = v.strip()
    proto = attrs.get("GeoPath3D-Protocol-Version")
    if proto != "1.0":
        fail(f"unexpected protocol version in manifest: {proto}")
    impl = attrs.get("Implementation-Version")
    m = re.search(r"geopath3d-(.+)\.jar$", os.path.basename(jar))
    expected = m.group(1) if m else None
    if not impl or (expected is not None and impl != expected):
        fail(f"implementation version {impl} does not match jar file version {expected}")
    if not any(n.endswith(".java") for n in s.namelist()):
        fail("sources jar contains no .java files")
    print(f"OK: {jar} entries={len(names)} protocol={proto} impl={impl} "
          f"sources={len(s.namelist())}")


if __name__ == "__main__":
    main()
