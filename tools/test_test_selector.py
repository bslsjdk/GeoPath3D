#!/usr/bin/env python3
"""Tests for the PHASE-28 incremental test selector dependency mapping.

Run: python3 -m unittest tools/test_test_selector.py -v
"""
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_selector as ts


class TestSelectorTests(unittest.TestCase):
    def sel(self, *files):
        return ts.select(list(files))

    def test_sipp_change_selects_sipp_and_related_planner_tests_no_fabric(self):
        r = self.sel("src/main/java/io/geopath3d/runtime/SippActionPlanner.java")
        self.assertEqual(r["scope"], "core-subset")
        self.assertFalse(r["fabric"], "SIPP change must NOT launch Fabric/Minecraft")
        names = {c.rsplit(".", 1)[-1] for c in r["test_classes"]}
        self.assertIn("Phase26SippTest", names)
        self.assertIn("Phase26PlannerTest", names)
        self.assertIn("Phase25TimePlannerTest", names)
        self.assertNotIn("MathTest", names, "unrelated math test should not run for SIPP change")

    def test_pure_math_change_runs_full_core_and_no_fabric(self):
        r = self.sel("src/main/java/io/geopath3d/math/Vector3.java")
        self.assertEqual(r["scope"], "core-full")
        self.assertFalse(r["fabric"], "pure core algorithm change must not start Fabric")

    def test_collision_change_expands_to_dependents(self):
        r = self.sel("src/main/java/io/geopath3d/collision/ContactPolicy.java")
        self.assertEqual(r["scope"], "core-full")  # collision is a shared foundation
        self.assertFalse(r["fabric"])

    def test_action_generator_change_selects_action_dependents_not_just_filename(self):
        # ActionGeneratorTest doesn't exist as a file; dependents must be found via import graph
        r = self.sel("src/main/java/io/geopath3d/action/ActionGenerator.java")
        self.assertEqual(r["scope"], "core-subset")
        names = {c.rsplit(".", 1)[-1] for c in r["test_classes"]}
        self.assertTrue({"Phase21ActionTest", "Phase21PlanningTest", "Phase25TimePlannerTest"} & names)
        self.assertFalse(r["fabric"])

    def test_fabric_main_change_triggers_fabric_tests(self):
        r = self.sel("fabric-adapter/src/main/java/io/geopath3d/fabric/FabricNavigationService.java")
        self.assertTrue(r["fabric"])
        self.assertNotEqual(r["scope"], "none")

    def test_fabric_test_only_change_triggers_only_fabric(self):
        r = self.sel("fabric-adapter/src/test/java/io/geopath3d/fabric/AdapterContractTest.java")
        self.assertTrue(r["fabric"])
        self.assertEqual(r["test_classes"], [], "fabric-only test edit must not force core suite")

    def test_unknown_or_build_change_falls_back_to_full(self):
        self.assertEqual(self.sel("some/random/unknown.dat")["scope"], "core-full")
        self.assertEqual(self.sel("build.gradle")["scope"], "core-full")

    def test_docs_only_change_runs_nothing(self):
        r = self.sel("docs/PHASE27-REPORT.md", "README.md")
        self.assertEqual(r["scope"], "none")
        self.assertFalse(r["fabric"])

    def test_known_dependencies_are_never_missed(self):
        # Every explicit import in a test must appear in its computed direct deps.
        root = Path(__file__).resolve().parent.parent
        all_tests = ts.discover_test_classes(root)
        deps = ts.test_direct_deps(all_tests, root)
        all_main = set()
        for p in (root / "src/main/java").rglob("*.java"):
            all_main.add(".".join(p.relative_to(root / "src/main/java").with_suffix("").parts))
        import re
        for tc in all_tests:
            p = root / "src/test/java" / Path(*tc.split(".")).with_suffix(".java")
            txt = p.read_text(encoding="utf-8")
            for imp in re.findall(r"import\s+(io\.geopath3d\.[A-Za-z0-9_.]+)\s*;", txt):
                if imp in all_main:
                    self.assertIn(imp, deps[tc], f"{tc} missed explicit import {imp}")

    def test_module_dependency_map_consistency(self):
        # All MODULE_DEPS targets are defined modules.
        for mod, deps in ts.MODULE_DEPS.items():
            self.assertIn(mod, ts.MODULE_PACKAGES)
            for d in deps:
                self.assertIn(d, ts.MODULE_PACKAGES)


if __name__ == "__main__":
    unittest.main()
