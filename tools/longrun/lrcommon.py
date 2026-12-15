#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Shared by tools/gcp/wrf_ref_run.py (run.parts), the LONGRUN prep scripts and assemble.py:
  lrcommon.py head REPO [EXPECTED]   the commit REPO's checkout is at, read from its .git files (the wrfref
                                     workflow's Debian container has no git program); exit 1 when it cannot be read,
                                     is not 40-hex or is not EXPECTED
  lrcommon.py inputs DIR             {file: sha256} of DIR's inputs (input_hashes) as JSON
  lrcommon.py contents DIR           writes DIR/contents.json: {file: sha256} of every other regular file of DIR and
                                     of its subdirectories (relative paths, e.g. lib/libm.so.6)
  lrcommon.py verify DIR             DIR's files (subdirectories included) exactly those of DIR/contents.json (no
                                     missing, extra, changed; a link counts as changed)
As a module: head(repo) (None when unreadable), sha256(path), input_hashes(dir), contents(dir), verify(dir)."""
import hashlib
import json
import os
import re
import sys

# a reference's inputs: every regular file of its base directory but outputs, seeds and records
NOT_INPUT = re.compile(r"(wrfout|wrfrst|auxhist\d+)_d\d\d_.*|longrun_manifest\.json|contents\.json|rsl\..*|.*\.log")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 22), b""):
            h.update(b)
    return h.hexdigest()


def input_hashes(d):
    return {f: sha256(os.path.join(d, f)) for f in sorted(os.listdir(d))
            if os.path.isfile(os.path.join(d, f)) and not NOT_INPUT.fullmatch(f)}


def files(d):
    """DIR's regular files below it, as relative paths (subdirectories included: base_LRKAGGLE/lib), contents.json
    of DIR itself left out; a link or special file is returned too (verify then reports it as changed)."""
    out = []
    for root, dirs, fs in os.walk(d):
        dirs.sort()
        for f in fs:
            r = os.path.relpath(os.path.join(root, f), d)
            if r != "contents.json":
                out.append(r)
    return sorted(out)


def contents(d):
    c = {f: sha256(os.path.join(d, f)) for f in files(d) if os.path.isfile(os.path.join(d, f))}
    with open(os.path.join(d, "contents.json"), "w") as f:
        json.dump(c, f, indent=1, sort_keys=True)
    return c


def verify(d):
    """[] or the differences of DIR against DIR/contents.json."""
    p = os.path.join(d, "contents.json")
    if not os.path.isfile(p):
        return [f"{d}: no contents.json"]
    with open(p) as f:
        want = json.load(f)
    have = set(files(d))
    bad = [f"{d}: missing {f}" for f in sorted(set(want) - have)]
    bad += [f"{d}: extra {f}" for f in sorted(have - set(want))]
    bad += [f"{d}: changed {f}" for f in sorted(set(want) & have)
            if os.path.islink(os.path.join(d, f)) or not os.path.isfile(os.path.join(d, f))
            or sha256(os.path.join(d, f)) != want[f]]
    return bad

HEX = re.compile(r"[0-9a-f]{40}")


def head(repo):
    g = os.path.join(repo, ".git")
    try:
        if os.path.isfile(g):  # a worktree or submodule: "gitdir: PATH"
            with open(g) as f:
                g = os.path.join(repo, f.read().split("gitdir:", 1)[1].strip())
        common = g
        if os.path.isfile(os.path.join(g, "commondir")):
            with open(os.path.join(g, "commondir")) as f:
                common = os.path.join(g, f.read().strip())
        with open(os.path.join(g, "HEAD")) as f:
            h = f.read().strip()
        for _ in range(5):
            if HEX.fullmatch(h):
                return h
            if not h.startswith("ref: "):
                return None
            ref = h[5:].strip()
            for d in (g, common):
                p = os.path.join(d, ref)
                if os.path.isfile(p):
                    with open(p) as f:
                        h = f.read().strip()
                    break
            else:
                h = None
                pk = os.path.join(common, "packed-refs")
                if os.path.isfile(pk):
                    with open(pk) as f:
                        for line in f:
                            x = line.split()
                            if len(x) == 2 and x[1] == ref:
                                h = x[0]
                if h is None:
                    return None
    except (OSError, IndexError):
        return None
    return None


def main(a):
    if a[:1] == ["head"] and len(a) in (2, 3):
        h = head(a[1])
        want = a[2] if len(a) == 3 else None
        if not h or (want is not None and h != want):
            print(f"lrcommon.py: {a[1]} is at {h or 'an unreadable commit'}" + (f", not {want}" if want else ""))
            return 1
        print(h)
        return 0
    if a[:1] == ["inputs"] and len(a) == 2:
        print(json.dumps(input_hashes(a[1]), sort_keys=True))
        return 0
    if a[:1] == ["contents"] and len(a) == 2:
        print(f"{a[1]}: contents.json, {len(contents(a[1]))} files")
        return 0
    if a[:1] == ["verify"] and len(a) == 2:
        bad = verify(a[1])
        print("\n".join(bad) if bad else f"{a[1]}: as its contents.json")
        return 1 if bad else 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
