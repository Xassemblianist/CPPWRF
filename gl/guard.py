#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# The verdict job's own check (the same check as the embedded one of CPPMPAS .github/workflows/cpu_suite.yml, kept
# here because it must not depend on the commit under test): every selected test of CTest's list (plan/tests.json)
# has results in the jobs' JUnit files, each CPU test (and each fixture setup CTest added) passed in every job that
# ran it, each GPU test was skipped (exit 77) and is not counted as passed; at least one CPU test; each top-level
# alternative of the cases selects a test beyond fixture setups.
#   guard.py LABELS CASES   (run in a directory holding plan/ and results/<job>/junit.xml)
import glob, json, re, sys
import xml.etree.ElementTree as ET
def labels(t):
    return next((p["value"] for p in t.get("properties", []) if p["name"] == "LABELS"), [])
tests = json.load(open("plan/tests.json"))["tests"]
chosen = {t["name"]: "gpu" in labels(t) for t in tests
          if (sys.argv[1] == "all" or (sys.argv[1] == "long") == ("long" in labels(t)))
          and re.search(sys.argv[2], t["name"])}
got = {}
for f in sorted(glob.glob("results/*/junit.xml")):
    for c in ET.parse(f).getroot().iter("testcase"):
        s = c.find("skipped")
        skip = c.get("status") == "notrun" and s is not None and s.get("message") == "SKIP_RETURN_CODE=77"
        got.setdefault(c.get("name"), set()).add("skipped" if skip else c.get("status"))
bad = [f"{n}: {','.join(sorted(got.get(n, ()))) or 'no result'}" for n, gpu in chosen.items()
       if got.get(n) != ({"skipped"} if gpu else {"run"})]
bad += [f"{n} (fixture setup added by CTest): {','.join(sorted(s))}" for n, s in got.items()
        if n not in chosen and s != {"run"}]
ncpu = sum(not gpu for gpu in chosen.values())
if ncpu == 0:
    bad.append("no CPU test selected")
# each top-level alternative of the cases must select a test that is not only a fixture setup
def alternatives(rx):
    out, cur, depth, cls, esc = [], "", 0, False, False
    for ch in rx:
        if esc:
            esc = False
        elif ch == "\\":
            esc = True
        elif cls:
            cls = ch != "]"
        elif ch == "[":
            cls = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
        elif ch == "|" and depth == 0:
            out.append(cur)
            cur = ""
            continue
        cur += ch
    return out + [cur]
setups = {t["name"] for t in tests if any(p["name"] == "FIXTURES_SETUP" for p in t.get("properties", []))}
if sys.argv[2]:
    for b in alternatives(sys.argv[2]):
        if not any(re.search(b, n) and n not in setups for n in chosen):
            bad.append(f"cases alternative {b!r} selects no test beyond fixture setups")
print(f"guard: {ncpu} CPU tests passed, {len(chosen) - ncpu} GPU tests skipped" if not bad else
      f"guard: FAILED, {len(bad)} problem(s):\n" + "\n".join(bad[:100]))
sys.exit(1 if bad else 0)
