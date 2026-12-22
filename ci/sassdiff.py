#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""sassdiff.py OLD NEW CXXFILT: device functions of two `cuobjdump -sass` listings, compared by their instructions.
Addresses, encodings and the 8-digit hashes nvcc puts into internal names are left out. Constant tables in the .nv
sections are not in the listing and are not compared."""
import collections, hashlib, re, subprocess, sys

# _GLOBAL__N__<hash>_<length>_<file>_cpp_<hash><length of the next name>...: the second one is followed by a digit
HASH = re.compile(r"_[0-9a-f]{8}(?:_\d+)?(?![0-9A-Za-z])|(?<=_cpp|._cu)_[0-9a-f]{8}(?=\d)")


def read(path):
    """{name without hashes: [(digest of the instructions, their number), ...]}, {that name: one name as written}"""
    fn, raw, name, h, n = collections.defaultdict(list), {}, None, None, 0
    def end():
        if name is not None: fn[name].append((h.hexdigest()[:16], n))
    for line in open(path, errors="replace"):
        m = re.match(r"\s*Function\s*:\s*(\S+)", line)
        if m:
            end(); name, h, n = HASH.sub("_H", m.group(1)), hashlib.sha256(), 0; raw[name] = m.group(1); continue
        m = re.match(r"\s*/\*[0-9a-f]{4,}\*/\s+(.*?;)", line)
        if m and name is not None:
            h.update((HASH.sub("_H", m.group(1)) + "\n").encode()); n += 1
    end()
    return fn, raw


(old, oraw), (new, nraw) = read(sys.argv[1]), read(sys.argv[2])
if not old or not new: sys.exit("sassdiff: a listing without functions")
rows = []
for f in sorted(set(old) | set(new)):
    a, b = sorted(old.get(f, [])), sorted(new.get(f, []))
    if a == b: continue
    rows.append(("added" if not a else "removed" if not b else "changed", sum(x[1] for x in a), sum(x[1] for x in b), f))
# a name that went and one that came with the same instructions: a kernel with another name (lambda numbers), not another code
gone = collections.defaultdict(list)
for r in rows:
    if r[0] == "removed": gone[tuple(sorted(old[r[3]]))].append(r)
for i, r in enumerate(rows):
    if r and r[0] == "added" and gone[k := tuple(sorted(new[r[3]]))]:
        rows[i] = ("renamed", sum(x[1] for x in k), r[2], r[3]); rows[rows.index(gone[k].pop())] = None
rows = [r for r in rows if r]
print(f"functions old {sum(map(len, old.values()))} new {sum(map(len, new.values()))}; differing names {len(rows)}: "
      + ", ".join(f"{k} {v}" for k, v in sorted(collections.Counter(r[0] for r in rows).items())))
d = subprocess.run([sys.argv[3]], input="\n".join(nraw.get(r[3]) or oraw[r[3]] for r in rows), capture_output=True, text=True).stdout.split("\n")
for r, s in zip(rows, d): print(*r[:3], s, r[3], sep="\t")
