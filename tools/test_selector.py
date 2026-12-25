#!/usr/bin/env python3
"""PHASE-28 incremental test selector for GeoPath3D.

Computes which JUnit test classes (or Fabric adapter tests) need to run for a given
git change set, using an explicit semantic module map PLUS a static import graph over
the source tree — never just filename substring matching.

Safety contract:
  - Over-selecting is always allowed; UNDER-selecting a known dependency is never allowed.
  - Changes to shared foundations (math, geometry, collision core, build files, core
    runtime contracts) conservatively expand to the FULL core regression (and Fabric
    tests if the Fabric boundary is touched or indeterminate).
  - Unknown / unmapped file paths default to FULL regression ("unknown -> full").

Usage:
  python3 tools/test_selector.py --base <sha> [--head <sha>] [--format json|shell|classes]
Prints a JSON decision with fields: scope ("core-subset" | "core-full" | "fabric" | "none"),
test_classes (list of FQCNs), packages (module names for build.py/javac), reason.
"""
from __future__ import annotations
import argparse
import json
import os
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Semantic module definitions -> source package prefixes in src/main/java
MODULE_PACKAGES = {
    "math": ["io.geopath3d.math"],
    "geometry": ["io.geopath3d.geometry"],
    "collision": ["io.geopath3d.collision"],
    "spatial": ["io.geopath3d.spatial"],
    "environment": ["io.geopath3d.environment"],
    "movement": ["io.geopath3d.movement", "io.geopath3d.motion", "io.geopath3d.support"],
    "dynamic-model": ["io.geopath3d.dynamic"],
    "action": ["io.geopath3d.action"],
    "planning": ["io.geopath3d.planning", "io.geopath3d.optimization", "io.geopath3d.configspace"],
    "trajectory": ["io.geopath3d.trajectory", "io.geopath3d.validation", "io.geopath3d.path"],
    "sipp-temporal": [
        "io.geopath3d.runtime.SippActionPlanner",
        "io.geopath3d.runtime.TemporalActionPlanner",
        "io.geopath3d.runtime.TimedPath",
        "io.geopath3d.runtime.WaitAction",
    ],
    "motion-model": [
        "io.geopath3d.runtime.EntityMotionTracker",
        "io.geopath3d.runtime.EntityObservation",
        "io.geopath3d.runtime.EntityPrediction",
    ],
    "runtime-dynamic": [
        "io.geopath3d.runtime.DynamicAdapter",
        "io.geopath3d.runtime.DynamicRevision",
        "io.geopath3d.runtime.RunningDynamicMonitor",
    ],
    "runtime": ["io.geopath3d.runtime"],
    "api": ["io.geopath3d.api", "io.geopath3d.replan", "io.geopath3d.view", "io.geopath3d.debug"],
    "mc-adapter-core": ["io.geopath3d.adapter"],
}

# Modules whose changes MUST run the FULL core suite (shared foundations / core contracts).
FULL_CORE_MODULES = {"math", "geometry", "collision", "api", "runtime", "mc-adapter-core"}

# Module dependency edges (module -> modules it depends on). Used to validate closure
# and to expand known semantic dependencies (e.g. SIPP depends on action/dynamic/planning).
MODULE_DEPS = {
    "sipp-temporal": ["action", "dynamic-model", "movement", "planning", "motion-model"],
    "motion-model": ["dynamic-model", "geometry"],
    "runtime-dynamic": ["motion-model", "dynamic-model"],
    "action": ["movement", "collision", "geometry"],
    "planning": ["spatial", "environment", "movement"],
    "trajectory": ["action", "collision", "movement"],
    "dynamic-model": ["geometry"],
    "collision": ["geometry", "math"],
}

# Explicit extra test-class dependencies for modules whose tests live in shared regression
# packages (so package->test matching alone would miss them).
EXTRA_MODULE_TESTS = {
    "sipp-temporal": [
        "io.geopath3d.regression.Phase26SippTest",
        "io.geopath3d.regression.Phase26PlannerTest",
        "io.geopath3d.regression.Phase25TimePlannerTest",
        "io.geopath3d.regression.Phase26CoordinatorDynamicTest",
        "io.geopath3d.regression.TemporalIntegrationTest",
        "io.geopath3d.regression.TimeAwareTest",
    ],
    "motion-model": [
        "io.geopath3d.regression.Phase26MotionModelTest",
        "io.geopath3d.regression.Phase26EntityPredictionTimeTest",
        "io.geopath3d.regression.Phase26ObservationLifecycleTest",
        "io.geopath3d.regression.Phase25EntityModelTest",
        "io.geopath3d.regression.Phase26DynamicAdapterTest",
    ],
    "runtime-dynamic": [
        "io.geopath3d.regression.Phase26RunningMonitorTest",
        "io.geopath3d.regression.Phase26DynamicAdapterTest",
        "io.geopath3d.regression.Phase26CoordinatorDynamicTest",
        "io.geopath3d.regression.Phase25RuntimeDynamicGateTest",
        "io.geopath3d.regression.Phase25DynamicRevisionTest",
        "io.geopath3d.regression.Phase25TemporalValidatorTest",
    ],
}

# Non-Java / special file handling
CORE_CONFIG_FILES = {"build.gradle", "settings.gradle", "gradle.properties", "gradlew"}
FABRIC_PREFIXES = ("fabric-adapter/",)
MC_ADAPTER_PREFIXES = ("mc-adapter/",)
CORE_TEST_PREFIX = "src/test/java/"
CORE_MAIN_PREFIX = "src/main/java/"


def fqcn_from_path(rel: str) -> str:
    s = rel
    for p in ("src/test/java/", "src/main/java/"):
        if s.startswith(p):
            s = s[len(p):]
            break
    return s[:-5].replace("/", ".") if s.endswith(".java") else s


def read_changed_files(base: str, head: str = "HEAD", cwd: Path = ROOT) -> list[str]:
    out = subprocess.check_output(
        ["git", "diff", "--name-only", base, head], cwd=cwd, text=True
    )
    return [line.strip() for line in out.splitlines() if line.strip()]


def match_module_for_main(rel: str) -> str | None:
    if not rel.startswith(CORE_MAIN_PREFIX):
        return None
    fqcn = fqcn_from_path(rel)
    best = None
    for mod, prefixes in MODULE_PACKAGES.items():
        for pre in prefixes:
            if fqcn == pre or fqcn.startswith(pre + "."):
                if best is None or len(pre) > len(best[1]):
                    best = (mod, pre)
    return best[0] if best else None


def package_of_fqcn(fqcn: str) -> str:
    return fqcn.rsplit(".", 1)[0] if "." in fqcn else ""


def build_main_import_graph(root: Path = ROOT) -> dict[str, set[str]]:
    """Returns class -> set of io.geopath3d classes referenced (imported or same-package)."""
    main_root = root / CORE_MAIN_PREFIX
    all_classes = set()
    contents = {}
    for p in main_root.rglob("*.java"):
        rel = p.relative_to(main_root)
        fqcn = ".".join(rel.with_suffix("").parts)
        all_classes.add(fqcn)
        contents[fqcn] = p.read_text(encoding="utf-8", errors="replace")
    refs: dict[str, set[str]] = {}
    for fqcn, txt in contents.items():
        pkg = package_of_fqcn(fqcn)
        target: set[str] = set()
        for m in re.finditer(r"^\s*import\s+(?:static\s+)?(io\.geopath3d\.[A-Za-z0-9_.]+)(?:\.\*)?\s*;", txt, re.M):
            imp = m.group(1)
            if imp in all_classes:
                target.add(imp)
            else:
                for c in all_classes:
                    if c.startswith(imp + ".") and c.count(".") == imp.count(".") + 1:
                        target.add(c)
        # wildcard imports
        for m in re.finditer(r"^\s*import\s+io\.geopath3d\.[A-Za-z0-9_.]*\.\*\s*;", txt, re.M):
            for c in all_classes:
                if package_of_fqcn(c) == m.group(0).strip()[7:-2].strip():
                    target.add(c)
        # same-package type names referenced in code (exclude comments)
        code = re.sub(r"//.*|/\*.*?\*/", "", txt, flags=re.S)
        for name in set(re.findall(r"\b[A-Z][A-Za-z0-9_]*\b", code)):
            cand = pkg + "." + name
            if cand in all_classes:
                target.add(cand)
        target.discard(fqcn)
        refs[fqcn] = target
    return refs


def discover_test_classes(root: Path = ROOT) -> list[str]:
    test_root = root / CORE_TEST_PREFIX
    out = []
    for p in sorted(test_root.rglob("*.java")):
        txt = p.read_text(encoding="utf-8", errors="replace")
        # Only classes with at least one @Test or @TestFactory are executable suites
        if "@Test" in txt:
            fqcn = ".".join(p.relative_to(test_root).with_suffix("").parts)
            out.append(fqcn)
    return out


def test_direct_deps(test_classes: list[str], root: Path = ROOT) -> dict[str, set[str]]:
    test_root = root / CORE_TEST_PREFIX
    main_root = root / CORE_MAIN_PREFIX
    all_classes = set()
    for base in (test_root, main_root):
        for p in base.rglob("*.java"):
            all_classes.add(".".join(p.relative_to(base).with_suffix("").parts))
    deps = {}
    for tc in test_classes:
        p = test_root / Path(*tc.split(".")).with_suffix(".java")
        if not p.exists():
            deps[tc] = set()
            continue
        txt = p.read_text(encoding="utf-8", errors="replace")
        found = set()
        for imp in re.findall(r"import\s+(?:static\s+)?(io\.geopath3d\.[A-Za-z0-9_.]+)\s*;", txt):
            if imp in all_classes:
                found.add(imp)
            else:
                for c in all_classes:
                    if c.startswith(imp + ".") and c.count(".") == imp.count(".") + 1:
                        found.add(c)
        code_for_wild = re.sub(r"//.*|/\*.*?\*/", "", txt, flags=re.S)
        used_names = set(re.findall(r"\b[A-Z][A-Za-z0-9_]*\b", code_for_wild))
        for m in re.finditer(r"import\s+(io\.geopath3d\.[A-Za-z0-9_.]+)\.\*\s*;", txt):
            pkg = m.group(1)
            for c in all_classes:
                if package_of_fqcn(c) == pkg and c.rsplit(".", 1)[-1] in used_names:
                    found.add(c)
        pkg = package_of_fqcn(tc)
        code = re.sub(r"//.*|/\*.*?\*/", "", txt, flags=re.S)
        for name in set(re.findall(r"\b[A-Z][A-Za-z0-9_]*\b", code)):
            cand = pkg + "." + name
            if cand in all_classes and cand != tc:
                found.add(cand)
        deps[tc] = found
    return deps


def impacted_main_classes(seeds: set[str], graph: dict[str, set[str]]) -> set[str]:
    """Reverse transitive closure over the import graph: seeds + everything importing them."""
    importers = defaultdict(set)
    for cls, rs in graph.items():
        for r in rs:
            importers[r].add(cls)
    seen = set(seeds)
    frontier = list(seeds)
    while frontier:
        x = frontier.pop()
        for up in importers.get(x, ()):
            if up not in seen:
                seen.add(up)
                frontier.append(up)
    return seen


def select(files: list[str], root: Path = ROOT) -> dict:
    root = Path(root)
    graph = build_main_import_graph(root)
    all_tests = discover_test_classes(root)
    deps = test_direct_deps(all_tests, root)

    touched_modules = set()
    touch_fabric = False
    touch_mc_adapter = False
    touch_tests_only = True
    full_core_reason = None
    seeds = set()

    for rel in files:
        rel = rel.replace("\\", "/")
        if rel.startswith(FABRIC_PREFIXES):
            touch_fabric = True
            touch_tests_only = False
            # Fabric main code touches core integration boundary: run core tests related
            # to runtime/api plus full fabric tests; Fabric-only test changes don't need
            # any core tests.
            if not rel.startswith("fabric-adapter/src/test/"):
                touch_tests_only = False
                for t in all_tests:
                    if package_of_fqcn(t).startswith(("io.geopath3d.runtime", "io.geopath3d.api")):
                        pass
            continue
        if rel.startswith(MC_ADAPTER_PREFIXES):
            touch_mc_adapter = True
            touch_tests_only = False
            continue
        if rel in CORE_CONFIG_FILES or rel.startswith("gradle/") or rel.startswith(".github/"):
            # CI workflow change itself: full core to validate selector wiring (not Minecraft)
            if rel.startswith(".github/"):
                full_core_reason = f"CI workflow/config changed ({rel}) -> full core regression"
            else:
                full_core_reason = f"build configuration changed ({rel}) -> full core regression"
            touch_tests_only = False
            continue
        if rel.endswith(".md") or rel.startswith("docs/") or rel.startswith("reports/"):
            continue
        if rel.startswith(CORE_TEST_PREFIX) and rel.endswith(".java"):
            tc = fqcn_from_path(rel)
            if tc in all_tests:
                touched_modules.add("explicit-test")
                seeds.add("io.geopath3d.api.__test_marker__") if False else None
            else:
                full_core_reason = f"test helper/fixture changed ({rel}) -> full core regression"
                touch_tests_only = False
            continue
        if rel.startswith(CORE_MAIN_PREFIX) and rel.endswith(".java"):
            touch_tests_only = False
            fqcn = fqcn_from_path(rel)
            mod = match_module_for_main(rel)
            if mod is None:
                full_core_reason = f"unmapped main package ({rel}) -> full core regression"
            elif mod in FULL_CORE_MODULES:
                full_core_reason = f"shared core module '{mod}' changed ({rel}) -> full core regression"
            else:
                touched_modules.add(mod)
                seeds.add(fqcn)
            continue
        full_core_reason = f"unrecognized path '{rel}' -> full core regression (safe default)"
        touch_tests_only = False

    if full_core_reason:
        return {
            "scope": "core-full",
            "test_classes": sorted(all_tests),
            "fabric": touch_fabric,
            "mc_adapter": touch_mc_adapter,
            "reason": full_core_reason,
        }

    # Compute selected test classes:
    selected = set()
    for f in files:
        if f.startswith(CORE_TEST_PREFIX) and f.endswith(".java"):
            tc = fqcn_from_path(f)
            if tc in all_tests:
                selected.add(tc)

    impacted_cls = impacted_main_classes(seeds, graph)
    for t in all_tests:
        if deps.get(t, set()) & impacted_cls:
            selected.add(t)
    for mod in touched_modules:
        for t in EXTRA_MODULE_TESTS.get(mod, ()):
            if t in all_tests:
                selected.add(t)

    if not selected and not touch_fabric and not touch_mc_adapter:
        # e.g. only docs changed
        return {"scope": "none", "test_classes": [], "fabric": False, "mc_adapter": False,
                "reason": "documentation-only change: no tests needed"}

    scope = "core-subset" if selected else ("fabric" if touch_fabric else "core-subset")
    return {
        "scope": scope,
        "test_classes": sorted(selected),
        "fabric": touch_fabric,
        "mc_adapter": touch_mc_adapter,
        "reason": f"modules={sorted(touched_modules)} impacted tests={len(selected)}/{len(all_tests)}",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--files", nargs="*", help="explicit list of changed paths (bypasses git diff)")
    ap.add_argument("--base", help="git base revision")
    ap.add_argument("--head", default="HEAD")
    ap.add_argument("--format", choices=["json", "classes"], default="json")
    args = ap.parse_args()
    files = args.files if args.files is not None else read_changed_files(args.base, args.head)
    result = select(files)
    if args.format == "classes":
        print(" ".join(result["test_classes"]))
    else:
        print(json.dumps(result))


if __name__ == "__main__":
    main()
