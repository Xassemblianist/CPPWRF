#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The release numbers of the documentation in one file: data/release_facts.toml.

The README, STATUS, USER_GUIDE, RELEASE_NOTES, FP32_IDENTITY and CHANGELOG repeat the numbers of a release (its
version, the commit and pipeline of the CPU CI, the suite / differential / ctest counts, the GPU checks and hosts). Each
repeated number stands in a span

    <!-- fact:KEY -->VALUE<!-- /fact -->

(on one line; the comments do not show in the rendered Markdown), and data/release_facts.toml holds KEY = "VALUE".
The version also goes to CMakeLists.txt (project VERSION), python/cppwrf/_version.py and CITATION.cff (version; and
date-released once release_date is a date). release_date is either a calendar date YYYY-MM-DD or the placeholder
"[DATE PENDING]"; any other value is refused (a malformed date would otherwise leave the last release's date-released
in CITATION.cff without a word).

  release_facts.py            rewrite every span (and the version lines) from data/release_facts.toml
  release_facts.py --check    exit 1 when a span or a version line differs from the facts, a span names a key the
                              facts lack, or a key of the facts is in no span (ctest docs_facts_current)
  release_facts.py --pending  print every key whose value is still a placeholder ("[... PENDING]"), with the
                              documents whose spans show it and the version-line files it goes to (release_date:
                              CITATION.cff, in no span); exit 1 when there is one or the facts have an error (run
                              before tagging: it must print nothing)
  --root DIR                  the repository (default: this checkout)
"""
import datetime
import os
import re
import sys
import tomllib

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = ("README.md", "CHANGELOG.md", "docs/STATUS.md", "docs/USER_GUIDE.md", "docs/RELEASE_NOTES.md",
        "docs/FP32_IDENTITY.md")
SPAN = re.compile(r"<!-- fact:([A-Za-z0-9_]+) -->(.*?)<!-- /fact -->")
PENDING = re.compile(r"\[[A-Z0-9 ]*PENDING\]")
DATE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
DATE_PENDING = "[DATE PENDING]"
# (file, pattern with one group: the value, the fact key it holds, required)
VERSION_LINES = (
    ("CMakeLists.txt", re.compile(r"^(project\(CPPWRF VERSION )([0-9.]+)( .*)$", re.M), "version"),
    ("python/cppwrf/_version.py", re.compile(r'^(__version__ = ")([0-9.]+)(")$', re.M), "version"),
    ("CITATION.cff", re.compile(r'^(version: ")([0-9.]+)(")$', re.M), "version"),
    ("CITATION.cff", re.compile(r'^(date-released: ")([0-9-]+)(")$', re.M), "release_date"),
)


def load(root):
    with open(os.path.join(root, "data", "release_facts.toml"), "rb") as f:
        facts = tomllib.load(f)
    bad = [k for k, v in facts.items() if not isinstance(v, str)]
    if bad:
        raise SystemExit(f"release_facts.toml: values must be strings: {', '.join(bad)}")
    for k in ("version", "release_date"):
        if k not in facts:
            raise SystemExit(f"release_facts.toml: no {k}")
    if not (facts["release_date"] == DATE_PENDING or is_date(facts["release_date"])):
        raise SystemExit(f"release_facts.toml: release_date = \"{facts['release_date']}\" is neither a date "
                         "YYYY-MM-DD nor \"[DATE PENDING]\"")
    return facts


def is_date(value):
    """A calendar date written YYYY-MM-DD (2026-02-30 is not one)."""
    if not DATE.match(value):
        return False
    try:
        datetime.date.fromisoformat(value)
    except ValueError:
        return False
    return True


def render_text(text, facts, used, errors, where):
    def sub(m):
        key = m.group(1)
        used.add(key)
        if key not in facts:
            errors.append(f"{where}: span names the key '{key}', which data/release_facts.toml lacks")
            return m.group(0)
        return f"<!-- fact:{key} -->{facts[key]}<!-- /fact -->"
    return SPAN.sub(sub, text)


def render_versions(root, facts, texts):
    """texts: path -> text (read here when missing); returns {path: new text} for the version lines."""
    out = {}
    for rel, pat, key in VERSION_LINES:
        value = facts[key]
        if key == "release_date" and not is_date(value):
            continue  # the placeholder (load refuses anything else): CITATION.cff keeps the last release's date until the date is known
        path = os.path.join(root, rel)
        if not os.path.exists(path):
            continue
        text = out.get(rel, texts.get(rel))
        if text is None:
            with open(path, encoding="utf-8") as f:
                text = f.read()
        if not pat.search(text):
            raise SystemExit(f"{rel}: no {key} line")
        out[rel] = pat.sub(lambda m: m.group(1) + value + m.group(3), text, count=1)
    return out


def run(root, mode):
    facts = load(root)
    used, errors, changed, shown = set(), [], [], {}
    for rel in DOCS:
        path = os.path.join(root, rel)
        if not os.path.exists(path):
            continue
        with open(path, encoding="utf-8") as f:
            text = f.read()
        for m in SPAN.finditer(text):
            shown.setdefault(m.group(1), []).append(rel)
        new = render_text(text, facts, used, errors, rel)
        if new != text:
            changed.append((rel, new))
    for rel, new in render_versions(root, facts, {}).items():
        with open(os.path.join(root, rel), encoding="utf-8") as f:
            if f.read() != new:
                changed.append((rel, new))
    used.update(k for _, _, k in VERSION_LINES)
    unused = sorted(set(facts) - used)
    errors += [f"data/release_facts.toml: the key '{k}' is in no span of {', '.join(DOCS)}" for k in unused]
    if mode == "pending":
        # every placeholder, shown in a span or not: release_date is in no span, only in CITATION.cff
        pend = sorted(k for k, v in facts.items() if PENDING.search(v))
        for k in pend:
            where = sorted(set(shown.get(k, []))) + sorted({rel for rel, _, key in VERSION_LINES if key == k})
            print(f"pending: {k} = {facts[k]} ({', '.join(where) or 'in no document'})")
        for e in errors:
            print(e)
        return 1 if pend or errors else 0
    if mode == "check":
        for rel, _ in changed:
            errors.append(f"{rel}: differs from data/release_facts.toml (run tools/release_facts.py)")
        for e in errors:
            print(e)
        if not errors:
            print(f"release facts: {len(facts)} keys, spans in {len({r for v in shown.values() for r in v})} files "
                  "current")
        return 1 if errors else 0
    for e in errors:
        print(e)
    if errors:
        return 1
    for rel, new in changed:
        with open(os.path.join(root, rel), "w", encoding="utf-8") as f:
            f.write(new)
        print(f"wrote {rel}")
    return 0


def main(argv):
    root = os.path.normpath(os.path.join(HERE, ".."))
    mode = "write"
    args = list(argv)
    while args:
        a = args.pop(0)
        if a == "--check":
            mode = "check"
        elif a == "--pending":
            mode = "pending"
        elif a == "--root" and args:
            root = args.pop(0)
        else:
            print(__doc__)
            return 2
    return run(root, mode)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
