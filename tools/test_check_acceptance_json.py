#!/usr/bin/env python3
"""Tests for the PHASE-34 acceptance JSON validator.

Run: python3 tools/test_check_acceptance_json.py
"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_acceptance_json as cav


def doc(results, kind="done", **extra):
    d = {"kind": kind, "results": results}
    d.update(extra)
    return d


def ok_results(names):
    return [{"scenario": n, "passed": True, "detail": ""} for n in names]


class CheckAcceptanceJsonTests(unittest.TestCase):
    def write(self, text):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        self.addCleanup(os.unlink, path)
        return path

    def test_all_passed(self):
        names = ["a", "b", "c"]
        r = cav.validate(doc(ok_results(names)), names, "t")
        self.assertTrue(r.ok, r.errors)
        self.assertEqual((r.passed, r.total, r.expected), (3, 3, 3))

    def test_one_scenario_failed(self):
        names = ["a", "b", "c"]
        res = ok_results(names)
        res[1]["passed"] = False
        r = cav.validate(doc(res), names, "t")
        self.assertFalse(r.ok)
        self.assertEqual(r.failed, ["b"])
        self.assertTrue(any("scenario b: passed=false" in e for e in r.errors))

    def test_missing_scenario(self):
        r = cav.validate(doc(ok_results(["a", "b"])), ["a", "b", "c"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("missing expected scenarios: c" in e for e in r.errors))

    def test_extra_scenario(self):
        r = cav.validate(doc(ok_results(["a", "b", "c", "d"])), ["a", "b", "c"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("unexpected scenarios: d" in e for e in r.errors))

    def test_duplicate_scenario(self):
        r = cav.validate(doc(ok_results(["a", "a", "b"])), ["a", "b"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("duplicate scenario names: a" in e for e in r.errors))

    def test_corrupt_json(self):
        path = self.write('{"kind": "done", "results": [')
        r = cav.validate_file(path, expected="a,b")
        self.assertFalse(r.ok)
        self.assertTrue(any("invalid JSON" in e for e in r.errors))

    def test_missing_file(self):
        r = cav.validate_file("/nonexistent/acceptance.json", expected="a")
        self.assertFalse(r.ok)
        self.assertTrue(any("cannot read" in e for e in r.errors))

    def test_partial_output_is_not_success(self):
        r = cav.validate(doc(ok_results(["a", "b"]), kind="partial", completed=2, total=2),
                         ["a", "b"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("partial" in e for e in r.errors))

    def test_missing_kind(self):
        d = doc(ok_results(["a"]))
        del d["kind"]
        r = cav.validate(d, ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("completion marker" in e for e in r.errors))

    def test_completed_total_mismatch(self):
        r = cav.validate(doc(ok_results(["a", "b"]), completed=1, total=2), ["a", "b"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("completed (1) != total (2)" in e for e in r.errors))

    def test_completed_total_equal_but_results_short(self):
        r = cav.validate(doc(ok_results(["a"]), completed=2, total=2), ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("completed (2) != len(results) (1)" in e for e in r.errors))

    def test_empty_results(self):
        r = cav.validate(doc([]), ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("results is empty" in e for e in r.errors))

    def test_name_mismatch(self):
        r = cav.validate(doc(ok_results(["a", "x"])), ["a", "b"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("missing expected scenarios: b" in e for e in r.errors))
        self.assertTrue(any("unexpected scenarios: x" in e for e in r.errors))

    def test_passed_null_or_missing_is_failure(self):
        res = [{"scenario": "a", "passed": None}, {"scenario": "b"}]
        r = cav.validate(doc(res), ["a", "b"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("not a boolean" in e for e in r.errors))

    def test_passed_string_true_is_not_boolean(self):
        r = cav.validate(doc([{"scenario": "a", "passed": "true"}]), ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("not a boolean" in e for e in r.errors))

    def test_non_object_result(self):
        r = cav.validate(doc([None, {"scenario": "a", "passed": True}]), ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("is not an object" in e for e in r.errors))

    def test_non_object_top_level(self):
        r = cav.validate([], ["a"], "t")
        self.assertFalse(r.ok)
        self.assertTrue(any("not an object" in e for e in r.errors))

    def test_suite_expected_names(self):
        self.assertEqual(len(cav.expected_names("phase25", None)), 20)
        self.assertEqual(len(cav.expected_names("phase21", None)), 13)
        self.assertEqual(len(cav.expected_names("acceptance", None)), 13)
        self.assertEqual(len(cav.expected_names("phase23", None)), 14)
        self.assertEqual(len(cav.expected_names("phase26", None)), 20)
        self.assertEqual(len(cav.expected_names("phase27", None)), 28)
        self.assertEqual(len(cav.expected_names("phase36", None)), 20)
        self.assertEqual(cav.expected_names(None, "x,y"), ["x", "y"])

    def test_unknown_suite_rejected(self):
        with self.assertRaises(ValueError):
            cav.expected_names("nope", None)

    def test_cli_exit_codes(self):
        names = ["a", "b"]
        good = self.write(json.dumps(doc(ok_results(names))))
        bad = self.write(json.dumps(doc([{"scenario": "a", "passed": False},
                                         {"scenario": "b", "passed": True}])))
        self.assertEqual(cav.main(["--file", good, "--expected", "a,b"]), 0)
        self.assertEqual(cav.main(["--file", bad, "--expected", "a,b"]), 1)

    def test_cli_json_summary(self):
        names = ["a"]
        good = self.write(json.dumps(doc(ok_results(names))))
        r = cav.validate_file(good, expected="a")
        self.assertTrue(r.as_dict()["ok"])
        self.assertEqual(r.as_dict()["passed"], 1)


if __name__ == "__main__":
    unittest.main()
