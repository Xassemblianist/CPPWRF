#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""make_data_tar.py OUT.tar OLD=NEW... -- TAR_PARTS...

The suite data tar of a long reference from wrfref refs tars downloaded beforehand (their parts PREFIX-refs.tar.partNNN,
each tar's parts in order, tars one after the other): the top-level directories OLD (e.g. base_LR7R8) packed as
wrf_runs/NEW (run_LR7_r8), owner and group root, every other directory left out. Refuses links, special members,
a missing OLD, an OLD found in two tars and a member found twice; each OLD's files must be exactly those of its
contents.json (assemble.py / prep_stage_a.sh write it) with their sha256, hashed as they are copied. The tar then goes through tools/longrun/stage_local_tars.sh (scan, parts,
upload, metadata), so that nothing is published before its scan (cppwrf-data's stage.yml uploads while it scans)."""
import hashlib
import io
import json
import os
import sys
import tarfile


class Hashing(io.RawIOBase):  # a member's data, hashed as tarfile copies it
    def __init__(self, f):
        self.f, self.h = f, hashlib.sha256()

    def readable(self):
        return True

    def readinto(self, b):
        n = self.f.readinto(b)
        self.h.update(memoryview(b)[:n])
        return n


class Parts(io.RawIOBase):  # the parts of one split tar as one stream
    def __init__(self, paths):
        self.paths, self.f = list(paths), None

    def readable(self):
        return True

    def readinto(self, b):
        while True:
            if self.f is None:
                if not self.paths:
                    return 0
                self.f = open(self.paths.pop(0), "rb")
            n = self.f.readinto(b)
            if n:
                return n
            self.f.close()
            self.f = None


def main(argv):
    if "--" not in argv or len(argv) < 4:
        print(__doc__)
        return 2
    i = argv.index("--")
    out, ren, parts = argv[0], dict(x.split("=", 1) for x in argv[1:i]), argv[i + 1:]
    tars = {}  # PREFIX -> its parts in order
    for p in parts:
        tars.setdefault(os.path.basename(p).rsplit("-refs.tar.part", 1)[0], []).append(p)
    seen, n, got, records = {}, 0, {}, {}
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)  # (OUT's directory may be new)
    try:
        n = pack(out + ".tmp", ren, tars, seen, got, records)
    except BaseException:
        if os.path.exists(out + ".tmp"):
            os.remove(out + ".tmp")
        raise
    missing = sorted(set(ren) - set(seen))
    if missing:
        os.remove(out + ".tmp")
        raise SystemExit(f"make_data_tar.py: no {', '.join(missing)} in {', '.join(tars)}")
    bad = []
    for top in ren:
        if top not in records:
            bad.append(f"{top}: no contents.json")
            continue
        have = {k: v for k, v in got.items() if k[0] == top}
        have = {k[1]: v for k, v in have.items()}
        bad += [f"{top}: missing {f}" for f in sorted(set(records[top]) - set(have))]
        bad += [f"{top}: extra {f}" for f in sorted(set(have) - set(records[top]))]
        bad += [f"{top}: changed {f}" for f in sorted(set(have) & set(records[top])) if have[f] != records[top][f]]
    if bad:
        os.remove(out + ".tmp")
        raise SystemExit("make_data_tar.py: not as contents.json: " + "; ".join(bad[:8]))
    os.replace(out + ".tmp", out)
    print(f"{out}: {n} files of {', '.join(f'{k} -> wrf_runs/{v}' for k, v in ren.items())}")
    return 0


def pack(tmp, ren, tars, seen, got, records):
    n, names = 0, set()
    with tarfile.open(tmp, "w:", format=tarfile.GNU_FORMAT) as o:
        for prefix, ps in tars.items():
            with tarfile.open(fileobj=io.BufferedReader(Parts(sorted(ps)), 1 << 20), mode="r|") as t:
                for m in t:
                    top, _, rest = m.name.partition("/")
                    if top not in ren:
                        continue
                    if (prefix, m.name.rstrip("/")) in names:  # (a repeated file is stored as a hard link)
                        raise SystemExit(f"make_data_tar.py: {prefix}: {m.name} twice")
                    names.add((prefix, m.name.rstrip("/")))
                    if m.issym() or m.islnk() or ".." in m.name.split("/") or not (m.isfile() or m.isdir()):
                        raise SystemExit(f"make_data_tar.py: {prefix}: {m.name}: a link or special member")
                    if seen.setdefault(top, prefix) != prefix:
                        raise SystemExit(f"make_data_tar.py: {top} in {seen[top]} and {prefix}")
                    if m.isfile() and "/" in rest:
                        raise SystemExit(f"make_data_tar.py: {prefix}: {m.name}: below a subdirectory")
                    m.name = f"wrf_runs/{ren[top]}" + (f"/{rest}" if rest else "")
                    m.uid = m.gid = 0
                    m.uname = m.gname = "root"
                    if m.isfile() and rest == "contents.json":
                        data = t.extractfile(m).read()
                        records[top] = json.loads(data)
                        o.addfile(m, io.BytesIO(data))
                    elif m.isfile():
                        hf = Hashing(t.extractfile(m))
                        o.addfile(m, io.BufferedReader(hf))
                        got[(top, rest)] = hf.h.hexdigest()
                    else:
                        o.addfile(m)
                    n += m.isfile()
    return n


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
