#!/usr/bin/env python3
"""Public API signature snapshot + compatibility gate for GeoPath3D.

The baseline is the public/protected API of v0.4.1 (the version mc-ai pins).
`extract` dumps every public/protected class, field and method signature of a
jar or a compiled classes directory using the JDK's own `javap -protected -s`
(so descriptors include erased parameter/return types and are exact binary
signatures). `check` fails on any breaking change relative to --baseline and,
when --snapshot is given, on any unrecorded drift from the recorded snapshot
(so every deliberate public API addition must update the snapshot file).

Signature file format (sorted, one record per line):
  # api-signatures-v1
  C|<class>|<kind>|<visibility>|<flags>
  F|<class>|<name>|<descriptor>|<visibility>|<flags>
  M|<class>|<name>|<descriptor>|<visibility>|<flags>
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import zipfile

HEADER = "# api-signatures-v1"
VIS_RANK = {"protected": 1, "public": 2}
MEMBER_MODS = {
    "public", "protected", "private", "static", "final", "abstract", "default",
    "synchronized", "native", "strictfp", "varargs", "transient", "volatile",
}
CLASS_MODS = {
    "public", "protected", "private", "static", "final", "abstract", "sealed",
    "non-sealed", "strictfp",
}
MEMBER_FLAGS = ("static", "final", "abstract", "default", "varargs")
CLASS_FLAGS = ("static", "final", "abstract", "sealed")


def _class_names_from_jar(path):
    with zipfile.ZipFile(path) as zf:
        names = []
        for n in zf.namelist():
            if n.endswith(".class") and not n.startswith("META-INF/"):
                names.append(n[:-6].replace("/", "."))
        return sorted(names)


def _class_names_from_dir(path):
    names = []
    for root, _dirs, files in os.walk(path):
        for f in files:
            if f.endswith(".class"):
                rel = os.path.relpath(os.path.join(root, f), path)
                names.append(rel[:-6].replace(os.sep, "."))
    return sorted(names)


def extract_signatures(target, is_jar):
    """Runs javap over all classes and returns sorted signature records."""
    classes = _class_names_from_jar(target) if is_jar else _class_names_from_dir(target)
    if not classes:
        raise SystemExit(f"no class files found in {target}")
    out_lines = []
    # javap can be called with all classes at once; 392 classes is well below ARG_MAX.
    cmd = ["javap", "-protected", "-s", "-classpath", target] + classes
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        sys.stderr.write(proc.stderr)
        raise SystemExit(f"javap failed for {target}")
    records = []
    cls = None          # (name, kind, visibility, flags) or None when non-public
    cls_seen = False
    pending = None
    for raw in proc.stdout.splitlines():
        line = raw.rstrip()
        if not line or line.startswith("Compiled from"):
            continue
        if not line.startswith(" "):
            header = line.strip()
            if header.endswith("{"):
                header = header[:-1].strip()
            cls = _parse_class_header(header)
            cls_seen = cls is not None
            pending = None
            if cls is not None:
                name, kind, vis, flags = cls
                records.append(f"C|{name}|{kind}|{vis}|{','.join(flags)}")
            continue
        if cls_seen and cls is not None:
            if line.startswith("  ") and not line.startswith("    "):
                pending = _parse_member_line(line.strip(), cls[0])
                continue
            if line.startswith("    ") and line.strip().startswith("descriptor:") and pending is not None:
                desc = line.split("descriptor:", 1)[1].strip()
                kind, name, vis, flags = pending
                records.append(f"{kind}|{cls[0]}|{name}|{desc}|{vis}|{','.join(flags)}")
                pending = None
    return sorted(set(records))


def _parse_class_header(header):
    tokens = header.split()
    kind = None
    kind_idx = None
    for i, tok in enumerate(tokens):
        if tok in ("class", "interface", "enum", "record"):
            kind = tok
            kind_idx = i
            break
    if kind is None or kind_idx is None or kind_idx + 1 >= len(tokens):
        return None
    mods = [t for t in tokens[:kind_idx] if t in CLASS_MODS]
    vis = "protected" if "protected" in mods else ("public" if "public" in mods else None)
    if vis is None:
        return None  # package-private/private class: not part of the public API
    name = tokens[kind_idx + 1]
    if name.endswith("{"):
        name = name[:-1]
    name = name.split("<", 1)[0]
    flags = [f for f in CLASS_FLAGS if f in mods]
    return (name, kind, vis, flags)


def _parse_member_line(line, class_name):
    tokens = line.split()
    mods = []
    i = 0
    while i < len(tokens) and tokens[i] in MEMBER_MODS:
        mods.append(tokens[i])
        i += 1
    vis = "protected" if "protected" in mods else ("public" if "public" in mods else None)
    rest = " ".join(tokens[i:])
    is_method = "(" in rest and rest.find("(") < rest.rfind(";")
    if vis is None:
        # private/package members are not printed by -protected, but guard anyway
        return None
    prefix = "M" if is_method else "F"
    if prefix == "M":
        before = rest[:rest.index("(")].strip()
        if before == class_name or before.replace("$", ".") == class_name:
            name = "<init>"
        elif before == class_name.rsplit(".", 1)[-1] or before == class_name.rsplit("$", 1)[-1]:
            # javap prints simple constructor names for nested classes in some JDK builds
            name = "<init>"
        else:
            m = re.search(r"([\w$]+)\s*$", before)
            name = m.group(1) if m else before
    else:
        name = rest.rstrip(";").split()[-1]
    flags = [f for f in MEMBER_FLAGS if f in mods]
    return (prefix, name, vis, flags)


def parse_signatures(text):
    """Parses a signature file into (classes, fields, methods) dicts."""
    classes, fields, methods = {}, {}, {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split("|")
        kind = parts[0]
        if kind == "C" and len(parts) == 5:
            flags = frozenset(f for f in parts[4].split(",") if f)
            classes[parts[1]] = (parts[2], parts[3], flags)
        elif kind == "F" and len(parts) == 6:
            flags = frozenset(f for f in parts[5].split(",") if f)
            fields[(parts[1], parts[2], parts[3])] = (parts[4], flags)
        elif kind == "M" and len(parts) == 6:
            flags = frozenset(f for f in parts[5].split(",") if f)
            methods[(parts[1], parts[2], parts[3])] = (parts[4], flags)
        else:
            raise ValueError(f"bad signature line: {line}")
    return classes, fields, methods


def _narrower(vis_from, vis_to):
    return VIS_RANK.get(vis_to, 0) < VIS_RANK.get(vis_from, 0)


def breaking_changes(baseline_text, current_text):
    """Returns a list of human-readable breaking changes from baseline to current."""
    b_cls, b_fields, b_methods = parse_signatures(baseline_text)
    c_cls, c_fields, c_methods = parse_signatures(current_text)
    problems = []
    for name, (kind, vis, flags) in sorted(b_cls.items()):
        if name not in c_cls:
            problems.append(f"class removed: {name}")
            continue
        ckind, cvis, cflags = c_cls[name]
        if kind != ckind:
            problems.append(f"class kind changed: {name} ({kind} -> {ckind})")
        if _narrower(vis, cvis):
            problems.append(f"class visibility narrowed: {name} ({vis} -> {cvis})")
        if "final" not in flags and "final" in cflags:
            problems.append(f"class became final: {name}")
        if "abstract" not in flags and "abstract" in cflags:
            problems.append(f"class became abstract: {name}")
        if "sealed" not in flags and "sealed" in cflags:
            problems.append(f"class became sealed: {name}")
        if ("static" in flags) != ("static" in cflags):
            problems.append(f"class static modifier changed: {name}")
    for key, (vis, flags) in sorted(b_fields.items()):
        cls_name, fname, desc = key
        label = f"field {cls_name}.{fname} {desc}"
        if key not in c_fields:
            problems.append(f"{label} removed or type changed")
            continue
        cvis, cflags = c_fields[key]
        if _narrower(vis, cvis):
            problems.append(f"{label} visibility narrowed ({vis} -> {cvis})")
        if ("static" in flags) != ("static" in cflags):
            problems.append(f"{label} static modifier changed")
        if "final" not in flags and "final" in cflags:
            problems.append(f"{label} became final")
    for key, (vis, flags) in sorted(b_methods.items()):
        cls_name, mname, desc = key
        label = f"method {cls_name}.{mname}{desc}"
        if key not in c_methods:
            problems.append(f"{label} removed or descriptor changed")
            continue
        cvis, cflags = c_methods[key]
        if _narrower(vis, cvis):
            problems.append(f"{label} visibility narrowed ({vis} -> {cvis})")
        if ("static" in flags) != ("static" in cflags):
            problems.append(f"{label} static modifier changed")
        if "final" not in flags and "final" in cflags:
            problems.append(f"{label} became final")
        if "abstract" not in flags and "abstract" in cflags:
            problems.append(f"{label} became abstract")
        if "varargs" in flags and "varargs" not in cflags:
            problems.append(f"{label} stopped being varargs")
    # Adding an abstract method to an existing public interface breaks implementors.
    for key, (vis, flags) in sorted(c_methods.items()):
        cls_name, mname, desc = key
        if key in b_methods:
            continue
        if cls_name not in b_cls:
            continue
        kind, _cvis, _cflags = b_cls[cls_name]
        if kind == "interface" and "abstract" in flags:
            problems.append(
                f"abstract method added to public interface {cls_name}: {mname}{desc}")
    return problems


def snapshot_drift(snapshot_text, current_text):
    """Returns (removed, added) exact signature lines between snapshot and current."""
    snap = set(l.strip() for l in snapshot_text.splitlines()
               if l.strip() and not l.strip().startswith("#"))
    cur = set(l.strip() for l in current_text.splitlines()
              if l.strip() and not l.strip().startswith("#"))
    return sorted(snap - cur), sorted(cur - snap)


def describe_diff(from_text, to_text):
    """Key-level API additions/changes for human-readable reports."""
    a_cls, a_f, a_m = parse_signatures(from_text)
    b_cls, b_f, b_m = parse_signatures(to_text)
    added_classes = sorted(set(b_cls) - set(a_cls))
    added_methods = sorted(set(b_m) - set(a_m))
    changed_methods = sorted(k for k in set(b_m) & set(a_m) if b_m[k] != a_m[k])
    added_fields = sorted(set(b_f) - set(a_f))
    return added_classes, added_methods, changed_methods, added_fields


def _read(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_ex = sub.add_parser("extract", help="extract public API signatures")
    src = p_ex.add_mutually_exclusive_group(required=True)
    src.add_argument("--jar", help="jar file to inspect")
    src.add_argument("--classes", help="compiled classes directory to inspect")
    p_ex.add_argument("--out", help="write signature file here (default stdout)")

    p_ck = sub.add_parser("check", help="check compatibility against a baseline")
    p_ck.add_argument("--baseline", required=True)
    p_ck.add_argument("--current", required=True)
    p_ck.add_argument("--snapshot", help="optional exact public API snapshot file")

    p_df = sub.add_parser("diff", help="show key-level public API additions/changes")
    p_df.add_argument("--from", dest="src", required=True)
    p_df.add_argument("--to", dest="dst", required=True)

    args = parser.parse_args(argv)

    if args.cmd == "extract":
        target = args.jar if args.jar else args.classes
        is_jar = bool(args.jar)
        sigs = extract_signatures(target, is_jar)
        text = HEADER + "\n" + "\n".join(sigs) + "\n"
        if args.out:
            with open(args.out, "w", encoding="utf-8") as fh:
                fh.write(text)
            print(f"wrote {len(sigs)} signatures to {args.out}")
        else:
            sys.stdout.write(text)
        return 0

    if args.cmd == "diff":
        a, b = _read(args.src), _read(args.dst)
        ac, am, cm, af = describe_diff(a, b)
        print(f"added classes ({len(ac)}):")
        for x in ac:
            print(f"  + {x}")
        print(f"added methods ({len(am)}):")
        for x in am:
            print(f"  + {x[0]}.{x[1]}{x[2]}")
        print(f"changed methods ({len(cm)}):")
        for x in cm:
            print(f"  ~ {x[0]}.{x[1]}{x[2]}")
        print(f"added fields ({len(af)}):")
        for x in af:
            print(f"  + {x[0]}.{x[1]} {x[2]}")
        return 0

    baseline = _read(args.baseline)
    current = _read(args.current)
    b_cls, b_f, b_m = parse_signatures(baseline)
    c_cls, c_f, c_m = parse_signatures(current)
    added_classes, added_methods, changed_methods, added_fields = describe_diff(baseline, current)
    problems = breaking_changes(baseline, current)
    print(f"baseline: {len(b_cls)} classes, {len(b_f)} fields, {len(b_m)} methods")
    print(f"current:  {len(c_cls)} classes, {len(c_f)} fields, {len(c_m)} methods")
    print(f"additions since baseline: {len(added_classes)} classes, "
          f"{len(added_methods)} methods, {len(added_fields)} fields, "
          f"{len(changed_methods)} modified methods")
    for x in added_classes:
        print(f"  + class {x}")
    for x in added_methods:
        print(f"  + method {x[0]}.{x[1]}{x[2]}")
    for x in added_fields:
        print(f"  + field {x[0]}.{x[1]} {x[2]}")
    for x in changed_methods:
        print(f"  ~ method {x[0]}.{x[1]}{x[2]}")
    exit_code = 0
    if problems:
        exit_code = 1
        print(f"BREAKING CHANGES vs baseline ({len(problems)}):", file=sys.stderr)
        for p in problems:
            print(f"  ! {p}", file=sys.stderr)
    else:
        print("OK: no breaking public API changes vs baseline")
    if args.snapshot:
        removed, added = snapshot_drift(_read(args.snapshot), current)
        if removed or added:
            exit_code = 1
            print("SNAPSHOT DRIFT: public API differs from recorded snapshot "
                  "(update api-compat snapshot deliberately when intended):", file=sys.stderr)
            for line in removed:
                print(f"  - {line}", file=sys.stderr)
            for line in added:
                print(f"  + {line}", file=sys.stderr)
        else:
            print("OK: public API matches recorded snapshot exactly")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
