#!/usr/bin/env python3
"""Self-tests for tools/check_api_compat.py (no JVM required)."""
import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_api_compat as api


BASE = """# api-signatures-v1
C|a.A|class|public|
F|a.A|X|I|public|static,final
M|a.A|<init>|()V|public|
M|a.A|run|(I)I|public|
C|a.I|interface|public|abstract
M|a.I|ok|()V|public|abstract
C|a.Protected|class|protected|
"""


class ApiCompatTest(unittest.TestCase):
    def test_identical_signatures_have_no_breaking_changes(self):
        self.assertEqual([], api.breaking_changes(BASE, BASE))

    def test_removed_method_and_removed_class_are_breaking(self):
        cur = "\n".join(l for l in BASE.splitlines() if "|run|" not in l and "|a.Protected|" not in l)
        problems = api.breaking_changes(BASE, cur)
        self.assertTrue(any("method a.A.run" in p for p in problems), problems)
        self.assertTrue(any("class removed: a.Protected" in p for p in problems), problems)

    def test_changed_descriptor_is_breaking(self):
        cur = BASE.replace("M|a.A|run|(I)I|public|", "M|a.A|run|(J)I|public|")
        problems = api.breaking_changes(BASE, cur)
        self.assertTrue(any("method a.A.run" in p for p in problems), problems)

    def test_visibility_narrowing_is_breaking(self):
        cur = BASE.replace("F|a.A|X|I|public|static,final", "F|a.A|X|I|protected|static,final")
        problems = api.breaking_changes(BASE, cur)
        self.assertTrue(any("visibility narrowed" in p for p in problems), problems)

    def test_adding_final_to_class_or_method_is_breaking(self):
        cur = BASE.replace("C|a.A|class|public|", "C|a.A|class|public|final")
        cur = cur.replace("M|a.A|run|(I)I|public|", "M|a.A|run|(I)I|public|final")
        problems = api.breaking_changes(BASE, cur)
        self.assertTrue(any("class became final: a.A" in p for p in problems), problems)
        self.assertTrue(any("method a.A.run" in p and "became final" in p for p in problems), problems)

    def test_new_method_on_class_is_compatible_but_snapshot_drift(self):
        cur = BASE + "M|a.A|extra|()V|public|\n"
        self.assertEqual([], api.breaking_changes(BASE, cur))
        removed, added = api.snapshot_drift(BASE, cur)
        self.assertEqual([], removed)
        self.assertEqual(["M|a.A|extra|()V|public|"], added)

    def test_new_default_method_on_interface_is_compatible_but_new_abstract_is_breaking(self):
        default_cur = BASE + "M|a.I|extra|()V|public|default\n"
        self.assertEqual([], api.breaking_changes(BASE, default_cur))
        abstract_cur = BASE + "M|a.I|extra|()V|public|abstract\n"
        problems = api.breaking_changes(BASE, abstract_cur)
        self.assertTrue(any("abstract method added to public interface a.I" in p for p in problems), problems)

    def test_static_flip_and_varargs_removal_are_breaking(self):
        cur = BASE.replace("M|a.A|run|(I)I|public|", "M|a.A|run|(I)I|public|static")
        problems = api.breaking_changes(BASE, cur)
        self.assertTrue(any("static modifier changed" in p for p in problems), problems)
        base_var = BASE.replace("M|a.A|run|(I)I|public|", "M|a.A|run|(I)I|public|varargs")
        self.assertTrue(any("stopped being varargs" in p
                            for p in api.breaking_changes(base_var, BASE)))

    def test_cli_exit_codes_and_snapshot_check(self):
        with tempfile.TemporaryDirectory() as td:
            p_base = os.path.join(td, "base.txt")
            p_cur = os.path.join(td, "cur.txt")
            p_snap = os.path.join(td, "snap.txt")
            for p, text in ((p_base, BASE), (p_cur, BASE),
                            (p_snap, BASE + "M|a.A|extra|()V|public|\n")):
                with open(p, "w", encoding="utf-8") as fh:
                    fh.write(text)
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                self.assertEqual(0, api.main(["check", "--baseline", p_base, "--current", p_cur]))
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                self.assertEqual(1, api.main(["check", "--baseline", p_base,
                                              "--current", p_cur, "--snapshot", p_snap]))
            self.assertIn("SNAPSHOT DRIFT", err.getvalue())
            with open(p_cur, "w", encoding="utf-8") as fh:
                fh.write(BASE.replace("M|a.A|run|(I)I|public|", ""))
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                self.assertEqual(1, api.main(["check", "--baseline", p_base, "--current", p_cur]))
            self.assertIn("BREAKING CHANGES", err.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
