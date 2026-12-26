#!/usr/bin/env python3
"""PHASE-34 strict validator for real-client acceptance JSON artifacts.

The Fabric client workflows used to trust "the client exited and the JSON file exists".
That let jobs report success while individual scenarios had passed=false (or while a
partial file was left behind by a killed client). This tool decides the CI result from
the real per-scenario results.

Checks (any failure => non-zero exit):
  - the file exists and is valid JSON (top-level object)
  - a final completion marker is present: kind == "done"; "partial" is never success
  - completed/total, when present, are integers with completed == total == len(results)
  - results is a non-empty list of objects
  - every result has a non-empty string scenario and a boolean passed that is True
  - scenario names are unique
  - the scenario set exactly equals the expected scenario set (no missing/extra)

Usage:
  python3 tools/check_acceptance_json.py --file fabric-adapter/build/phase21.json --suite phase21
  python3 tools/check_acceptance_json.py --file out.json --expected a,b,c
"""
from __future__ import annotations
import argparse
import json
import sys

# Expected scenario names, mirroring the NAMES arrays of the real-client harnesses.
SUITES = {
    "acceptance": [
        "flat_walk", "detour_wall", "turn_waypoint", "manual_takeover", "blocked_ahead",
        "block_placed_on_path", "deviation", "new_request", "world_switch", "arrival_release",
        "unsupported_motion", "visual_optional", "chunk_unload",
    ],
    "phase21": [
        "flat_walk", "slab_step_up", "stairs_up", "stairs_down", "jump_one_block",
        "jump_ceiling_blocked", "pillar_too_high_unreachable", "manual_takeover_in_flight",
        "refresh_during_jump", "no_teleport_walk", "autojump_disabled_restored",
        "jump_single_press", "arrive_releases_input",
    ],
    "phase25": [
        "static_entity_on_path", "crossing_path_early", "same_direction", "oncoming_pass",
        "left_before_arrival", "departure_time_matters", "wait_then_arrive",
        "entity_jump_arc", "entity_near_landing", "direction_change",
        "sudden_acceleration", "entity_removed", "new_entity_enters",
        "observation_expired", "unknown_capability", "two_entities",
        "entity_teleport", "exec_envelope_risk", "exec_entity_vanish", "entity_plus_static",
    ],
    "phase23": [
        "stone_to_ice_replan", "ice_to_stone_replan", "feet_material_change",
        "material_no_geometry_change", "obstacle_added_replan", "obstacle_removed_replan",
        "outside_corridor_no_replan", "refresh_during_planning", "unload_during_planning",
        "continuous_changes_retry_exhausted", "manual_takeover_no_resume",
        "world_switch_no_write", "replan_arrive", "replan_fail_release",
    ],
    "phase26": [
        "static_entity_on_path", "crossing_path", "same_direction", "oncoming",
        "entity_leaves_path", "different_departure_time", "safe_wait", "unsafe_wait",
        "jump_arc_entity", "landing_entity", "direction_change", "sudden_acceleration",
        "entity_disappears", "new_entity_enters", "prediction_expired", "unknown_motion",
        "entity_teleport", "two_entities", "dynamic_plus_static", "plan_time_dynamic_change",
    ],
    "phase36": [
        "action_sequence_start_rest", "landing_rest", "jump_single_press", "wait_zero_control",
        "manual_takeover_release", "autojump_restore", "soft_deviation_recovery",
        "hard_deviation_stop", "block_added_mid_action", "support_removed", "chunk_unload",
        "reload_during_recovery", "airborne_jump_invalidation", "airborne_fall_invalidation",
        "unsafe_landing", "second_airborne_invalidation", "stale_generation_discarded",
        "death_release", "world_switch_release", "disconnect_release",
    ],
    "phase27": [
        "static_entity_on_path", "crossing_path", "same_direction", "oncoming",
        "entity_leaves_path", "different_departure_time", "safe_wait", "unsafe_wait",
        "jump_arc_entity", "landing_entity", "direction_change", "sudden_acceleration",
        "entity_disappears", "new_entity_enters", "prediction_expired", "unknown_motion",
        "entity_teleport", "two_entities", "dynamic_plus_static", "plan_time_dynamic_change",
        "wait_node_execution", "entity_changes_direction_in_wait", "entity_disappears_in_wait",
        "entity_teleports_in_wait", "revision_change_before_publish",
        "revision_change_after_publish_before_start", "revision_change_during_recovery",
        "low_frequency_observation",
    ],
}


class Result:
    def __init__(self, label: str, ok: bool, errors: list[str], passed: int, total: int,
                 expected: int, failed: list[str]):
        self.label = label
        self.ok = ok
        self.errors = errors
        self.passed = passed
        self.total = total
        self.expected = expected
        self.failed = failed

    def as_dict(self) -> dict:
        return {
            "label": self.label, "ok": self.ok, "errors": self.errors,
            "passed": self.passed, "total": self.total, "expected": self.expected,
            "failed": self.failed,
        }


def expected_names(suite: str | None, expected: str | None) -> list[str]:
    if expected:
        return [n.strip() for n in expected.split(",") if n.strip()]
    if suite:
        if suite not in SUITES:
            raise ValueError(f"unknown suite: {suite}")
        return list(SUITES[suite])
    return []


def validate(data, expected: list[str], label: str = "acceptance") -> Result:
    errors: list[str] = []
    failed: list[str] = []
    if not isinstance(data, dict):
        return Result(label, False, ["top-level JSON value is not an object"], 0, 0,
                      len(expected), [])

    kind = data.get("kind")
    if kind is None:
        errors.append("missing final completion marker (kind)")
    elif kind == "partial":
        errors.append("kind=partial is not a completed run")
    elif kind != "done":
        errors.append(f"unexpected kind={kind!r} (expected 'done')")

    results = data.get("results")
    if not isinstance(results, list):
        errors.append("results is missing or not a list")
        results = []
    if len(results) == 0:
        errors.append("results is empty")

    completed = data.get("completed")
    total = data.get("total")
    if completed is not None or total is not None:
        if not isinstance(completed, int) or isinstance(completed, bool):
            errors.append("completed is missing or not an integer")
        if not isinstance(total, int) or isinstance(total, bool):
            errors.append("total is missing or not an integer")
        if isinstance(completed, int) and isinstance(total, int) and completed != total:
            errors.append(f"completed ({completed}) != total ({total})")
        if isinstance(completed, int) and completed != len(results):
            errors.append(f"completed ({completed}) != len(results) ({len(results)})")
        if isinstance(total, int) and total != len(results):
            errors.append(f"total ({total}) != len(results) ({len(results)})")

    names: list[str] = []
    passed_count = 0
    for i, r in enumerate(results):
        if not isinstance(r, dict):
            errors.append(f"results[{i}] is not an object")
            continue
        name = r.get("scenario")
        if not isinstance(name, str) or not name:
            errors.append(f"results[{i}] has missing/invalid scenario name")
            name = f"<unnamed[{i}]>"
        names.append(name)
        passed = r.get("passed")
        if not isinstance(passed, bool):
            errors.append(f"scenario {name}: passed is missing or not a boolean ({passed!r})")
        elif passed:
            passed_count += 1
        else:
            failed.append(name)
            errors.append(f"scenario {name}: passed=false")

    seen = set()
    dups = []
    for n in names:
        if n in seen:
            dups.append(n)
        seen.add(n)
    if dups:
        errors.append("duplicate scenario names: " + ", ".join(sorted(set(dups))))

    if expected:
        exp = set(expected)
        missing = [n for n in expected if n not in seen]
        extra = sorted(seen - exp)
        if missing:
            errors.append("missing expected scenarios: " + ", ".join(missing))
        if extra:
            errors.append("unexpected scenarios: " + ", ".join(extra))

    ok = not errors
    return Result(label, ok, errors, passed_count, len(results), len(expected), failed)


def validate_file(path: str, suite: str | None = None, expected: str | None = None) -> Result:
    label = suite or path
    exp = expected_names(suite, expected)
    try:
        with open(path, "r", encoding="utf-8") as f:
            text = f.read()
    except OSError as e:
        return Result(label, False, [f"cannot read {path}: {e}"], 0, 0, len(exp), [])
    try:
        data = json.loads(text)
    except json.JSONDecodeError as e:
        return Result(label, False, [f"invalid JSON: {e}"], 0, 0, len(exp), [])
    return validate(data, exp, label)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="strict acceptance JSON validator (PHASE-34)")
    ap.add_argument("--file", required=True, help="acceptance JSON path")
    ap.add_argument("--suite", choices=sorted(SUITES), help="built-in expected scenario set")
    ap.add_argument("--expected", help="comma-separated expected scenario names (overrides --suite)")
    ap.add_argument("--label", default=None, help="label for the report")
    ap.add_argument("--json", action="store_true", help="print a machine-readable summary")
    args = ap.parse_args(argv)

    try:
        res = validate_file(args.file, args.suite, args.expected)
    except ValueError as e:
        print(f"[acceptance-json] ERROR: {e}", file=sys.stderr)
        return 2
    if args.label:
        res.label = args.label

    if args.json:
        print(json.dumps(res.as_dict(), ensure_ascii=False))
    else:
        status = "PASS" if res.ok else "FAIL"
        print(f"[acceptance-json] {status} {res.label}: {res.passed}/{res.total} passed"
              f" (expected {res.expected})")
        for e in res.errors:
            print(f"  - {e}")
    return 0 if res.ok else 1


if __name__ == "__main__":
    sys.exit(main())
