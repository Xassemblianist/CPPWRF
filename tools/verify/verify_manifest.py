#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The data manifest of tools/verify/verify_my_machine.py (maintainers; docs/VERIFY.md).

  verify_manifest.py [--tag data-v1] [--extra-tags data-v3] [--repo Xassemblianist/cppwrf-data] [--cache DIR]
                     [--base URL] [--check]

For the curated cases of tools/verify/verify_cases.json (and their GPU twins) it lists the files the checks read,
from tests/verify/case_data.py's model of each case (needs()): every entry directly in the directory of each WRF
reference file (wrfout, namelist.input, myoutfields.txt, auxhist and wrfrst files that wrf_suite.py looks for
there), the other files it names, the input files of the directories its configuration names, and the targets of
their links. The data is the public release (data-v1 of github.com/Xassemblianist/cppwrf-data) as the full suite
unpacks it: the tars of tests/verify/vm_data.txt in that order, a later tar's file replacing an earlier one's, then
the NAME.tar.links tars. No tar is downloaded whole: the tar headers are read with HTTP range requests to find each
member's place, and each needed file is read once for its sha256 (kept in --cache, default
${CPPWRF_SCRATCH:-~/cppwrf_scratch}/verify_manifest_cache).

The tars may be spread over several releases (a GitHub release holds at most 1000 assets): --tag first, then the
--extra-tags releases in order (one that does not exist yet is left out); a tar comes from the first release that
lists it (cppwrf-data's ci/fetch_data.sh does the same). --base: the releases' URL with {tag} (a mirror; tests).

Writes tools/verify/verify_data.tsv:
  # lines: the release, the date, the tars' part sizes (T tar bytes sha256-of-TARS.txt-row part-size ...), the release
    of each tar that is not --tag's (R tar tag)
  F <path> <bytes> <sha256> <tar> <offset of the data in the tar> <cases>
  L <path> <link target> <tar> <cases>
--check: exit 1 if the file on disk differs from what would be written (the date line aside).
"""
import argparse
import gzip
import hashlib
import io
import json
import os
import re
import sys
import tarfile
import time
import urllib.request
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tests", "verify"))
OUTPUT = re.compile(r"(wrfout|wrfrst|auxhist\d+)_d\d\d_.*|rsl\..*|.*\.log")


def fetch(url, rng=None, tries=6, missing_ok=False):
    for i in range(tries):
        try:
            req = urllib.request.Request(url, headers={"Range": f"bytes={rng[0]}-{rng[1]}"} if rng else {})
            with urllib.request.urlopen(req, timeout=120) as r:
                return r.read()
        except Exception as e:  # noqa: BLE001
            if missing_ok and getattr(e, "code", None) == 404:
                return None
            if i == tries - 1:
                raise
            print(f"  retry {url.rsplit('/', 1)[-1]} {rng}: {e}", file=sys.stderr)
            time.sleep(3 * (i + 1))


def part_sizes(base, parts):
    out = []
    for p in parts:
        req = urllib.request.Request(f"{base}/{p}", method="HEAD")
        with urllib.request.urlopen(req, timeout=120) as r:
            out.append(int(r.headers["Content-Length"]))
    return out


class TarParts(io.RawIOBase):
    """A tar published as parts, read with range requests (read-ahead for the headers of small members)."""

    def __init__(self, base, parts, sizes, ahead=1 << 20):
        self.base, self.parts, self.sizes, self.ahead = base, parts, sizes, ahead
        self.total, self.pos, self.buf, self.buf0 = sum(sizes), 0, b"", 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = off if whence == 0 else self.pos + off if whence == 1 else self.total + off
        return self.pos

    def span(self, a, b):
        """Bytes [a, b) of the whole tar."""
        out, start = [], 0
        for p, s in zip(self.parts, self.sizes):
            lo, hi = max(a, start), min(b, start + s)
            if lo < hi:
                out.append(fetch(f"{self.base}/{p}", (lo - start, hi - start - 1)))
            start += s
        return b"".join(out)

    def read(self, n=-1):
        if n < 0:
            n = self.total - self.pos
        n = min(n, self.total - self.pos)
        if n <= 0:
            return b""
        if not (self.buf0 <= self.pos and self.pos + n <= self.buf0 + len(self.buf)):
            self.buf0 = self.pos
            self.buf = self.span(self.pos, min(self.total, self.pos + max(n, self.ahead)))
        out = self.buf[self.pos - self.buf0:self.pos - self.buf0 + n]
        self.pos += n
        return out

    def readinto(self, b):
        d = self.read(len(b))
        b[:len(d)] = d
        return len(d)


class Index:
    """The data as the full suite unpacks it: name -> (type, link target, tar); the last tar's entry wins."""

    def __init__(self):
        self.ent, self.kids = {}, defaultdict(set)

    def add(self, tar, typ, name, link):
        name = name.rstrip("/")
        name = name[2:] if name.startswith("./") else name
        self.ent[name] = (typ, link, tar)
        self.kids[os.path.dirname(name)].add(name)

    def target(self, name):
        typ, link, _ = self.ent[name]
        if typ != "2" or not link or link.startswith("/"):
            return None
        return os.path.normpath(os.path.join(os.path.dirname(name), link))

    def resolve(self, path, via):
        parts, cur, n = path.split("/"), "", 0
        while parts:
            cur = parts.pop(0) if not cur else cur + "/" + parts.pop(0)
            if cur in self.ent and self.ent[cur][0] == "2" and parts:
                via.add(cur)
                t = self.target(cur)
                n += 1
                if t is None or n > 40:
                    return None
                cur = t
        return cur

    def closure(self, names):
        out, todo = set(), list(names)
        while todo:
            e = todo.pop()
            if e in out or e not in self.ent:
                continue
            out.add(e)
            t = self.target(e)
            if t is None:
                continue
            via = set()
            r = self.resolve(t, via)
            todo += list(via)
            if r is None:
                continue
            if r in self.ent:
                todo.append(r)
            else:
                todo += list(self.kids.get(r, ()))
        return out

    def at(self, path, outputs=True):
        """The entry `path`, or a directory's entries directly in it (WRF's outputs only with `outputs`)."""
        via = set()
        r = self.resolve(path, via)
        out = set(via)
        if r is None:
            return out
        if r in self.ent and r not in self.kids:
            out.add(r)
        for e in self.kids.get(r, ()):
            if outputs or not OUTPUT.fullmatch(os.path.basename(e)):
                out.add(e)
        return out


def vm_order():
    return [x.strip() for x in open(os.path.join(REPO, "tests", "verify", "vm_data.txt"))
            if x.strip() and not x.startswith("#")]


def winners(index_rows, link_rows=()):
    """Index of the release: INDEX.tsv rows (tar, type, name, link) in vm_data.txt's order, then the .links tars'."""
    order = {t: i for i, t in enumerate(vm_order())}
    rows = [r for r in index_rows if r[1] != "5"]
    rows.sort(key=lambda r: order.get(r[0], 10 ** 6))  # stable: a tar's own order kept
    idx = Index()
    for r in list(rows) + list(link_rows):
        idx.add(r[0], r[1], r[2], r[3])
    return idx


def case_entries(idx, name):
    import case_data
    import wrf_suite
    files, dirs = case_data.needs(name)
    want = set()
    case = next((c for c in wrf_suite.CASES if c[0] == name), None)
    refs = []
    if case:
        wo = case[4]
        refs = list(wo.values()) if isinstance(wo, dict) else [wo]
    for w in refs:  # the reference directories whole
        want |= idx.at(os.path.dirname(case_data.rel(w)), outputs=True)
    for p, req in files.items():
        if "*" in p:
            pat = re.compile(re.escape(p).replace(r"\*", ".*"))
            hit = {q for q in idx.kids.get(os.path.dirname(p), ()) if pat.fullmatch(q)}
            if req and not hit:
                sys.exit(f"{name}: {p}: not in the release")
            want |= hit
        else:
            got = idx.at(p)
            if req and not got:
                sys.exit(f"{name}: {p}: not in the release")
            want |= got
    for d in dirs:
        got = idx.at(d, outputs=False)
        if not got:
            sys.exit(f"{name}: {d}: not in the release")
        want |= got
    return idx.closure(want)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="data-v1")
    ap.add_argument("--extra-tags", default="data-v3", help="comma list of the tar releases after --tag")
    ap.add_argument("--base", default="", help="URL of the releases with {tag} (default: GitHub's)")
    ap.add_argument("--repo", default="Xassemblianist/cppwrf-data")
    ap.add_argument("--cache", default=os.path.join(os.environ.get("CPPWRF_SCRATCH", os.path.expanduser("~/cppwrf_scratch")),
                                                    "verify_manifest_cache"))
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    def base_of(tag):
        return (a.base or "https://github.com/{repo}/releases/download/{tag}").replace("{repo}", a.repo).replace(
            "{tag}", tag)
    os.makedirs(a.cache, exist_ok=True)
    # the releases' metadata: a tar (and its parts, its .links tar) from the first release that lists it
    sums, tars_txt, rows, release = [], {}, [], {}  # release: tar or asset -> tag
    for i, tag in enumerate([a.tag] + [t for t in a.extra_tags.split(",") if t.strip()]):
        tag, b = tag.strip(), base_of(tag.strip())
        s = fetch(f"{b}/SHA256SUMS", missing_ok=i > 0)
        if s is None:
            print(f"release {tag}: none", file=sys.stderr)
            continue
        new_tars = {ln.split()[0]: ln.split() for ln in fetch(f"{b}/TARS.txt").decode().split("\n")
                    if ln.strip() and ln.split()[0] not in tars_txt}
        for ln in s.decode().split("\n"):
            f = ln.split()
            if len(f) == 2 and f[1] not in release:
                sums.append(ln)
                release[f[1]] = tag
        for t in new_tars:
            release[t] = tag
        tars_txt.update(new_tars)
        rows += [r for r in (ln.rstrip("\n").split("\t")[:4] for ln in
                             gzip.decompress(fetch(f"{b}/INDEX.tsv.gz")).decode().split("\n") if ln.count("\t") >= 3)
                 if r[0] in new_tars]
    link_rows = []
    for ln in sums:  # the NAME.tar.links tars (links between reference directories), unpacked after every tar
        f = ln.split()
        if len(f) == 2 and f[1].endswith(".links"):
            blob = fetch(f"{base_of(release[f[1]])}/{f[1]}")
            if hashlib.sha256(blob).hexdigest() != f[0]:
                sys.exit(f"{f[1]}: sha256 differs from SHA256SUMS")
            for m in tarfile.open(fileobj=io.BytesIO(blob)):
                if m.issym():
                    link_rows.append((f[1], "2", m.name, m.linkname))
                elif not m.isdir():
                    sys.exit(f"{f[1]}: {m.name} is no link")
    idx = winners(rows, link_rows)
    cases = json.load(open(os.path.join(HERE, "verify_cases.json")))["cases"]
    used = defaultdict(list)  # entry -> cases
    for c in cases:
        for n in [c["name"]] + ([c["gpu"]] if c.get("gpu") else []):
            for e in case_entries(idx, n):
                used[e].append(n)
    need = defaultdict(set)  # tar -> file members wanted
    for e in used:
        typ, link, tar = idx.ent[e]
        if typ in ("0", "1"):
            need[tar].add(e)
    lines, tar_lines, rel_lines = [], [], []
    for tar in sorted(need):
        base = base_of(release.get(tar, a.tag))
        if release.get(tar, a.tag) != a.tag:
            rel_lines.append(f"# R {tar} {release[tar]}")
        parts = sorted(ln.split()[1] for ln in sums if re.fullmatch(r"[0-9a-f]{64}  " + re.escape(tar) + r"\.part\d+", ln))
        sizes = part_sizes(base, parts)
        if tar not in tars_txt or sum(sizes) != int(tars_txt[tar][1]):
            sys.exit(f"{tar}: the parts' sizes do not add up to TARS.txt's")
        tar_lines.append(f"# T {tar} {tars_txt[tar][1]} {tars_txt[tar][2]} " + " ".join(map(str, sizes)))
        src = TarParts(base, parts, sizes)
        members, left = {}, set(need[tar])
        print(f"{tar}: {len(left)} members wanted, scanning headers", file=sys.stderr)
        tf = tarfile.open(fileobj=io.BufferedReader(src, 512), mode="r:")
        for m in tf:  # every header: a hard link's target can come before or after it, a later copy of a name wins
            n = m.name[2:] if m.name.startswith("./") else m.name
            members[n.rstrip("/")] = m
        for e in sorted(left):
            m = members.get(e)
            if m is None:
                sys.exit(f"{tar}: no member {e}")
            hops = 0
            while m.islnk() and hops < 10:
                ln = m.linkname[2:] if m.linkname.startswith("./") else m.linkname
                m, hops = members[ln], hops + 1
            if not m.isreg():
                sys.exit(f"{tar}: {e} is no regular file")
            key = f"{tar}.{m.offset_data}.{m.size}"
            cpath = os.path.join(a.cache, key)
            if not (os.path.exists(cpath) and os.path.getsize(cpath) == m.size):
                h, got = hashlib.sha256(), 0
                with open(cpath + ".tmp", "wb") as f:
                    while got < m.size:
                        b = src.span(m.offset_data + got, m.offset_data + min(m.size, got + (64 << 20)))
                        f.write(b)
                        got += len(b)
                os.replace(cpath + ".tmp", cpath)
            h = hashlib.sha256()
            with open(cpath, "rb") as f:
                for b in iter(lambda: f.read(8 << 20), b""):
                    h.update(b)
            lines.append(f"F\t{e}\t{m.size}\t{h.hexdigest()}\t{tar}\t{m.offset_data}\t{','.join(sorted(set(used[e])))}")
    for e in sorted(used):
        typ, link, tar = idx.ent[e]
        if typ == "2":
            lines.append(f"L\t{e}\t{link}\t{tar}\t{','.join(sorted(set(used[e])))}")
        elif typ not in ("0", "1"):
            sys.exit(f"{e}: type {typ}")
    head = [f"# The data of tools/verify/verify_my_machine.py: made by tools/verify/verify_manifest.py, do not edit.",
            f"# release {a.repo} {a.tag}",
            f"# date {time.strftime('%Y-%m-%d', time.gmtime())}"] + tar_lines + rel_lines
    text = "\n".join(head + sorted(lines)) + "\n"
    path = os.path.join(HERE, "verify_data.tsv")
    if a.check:
        def strip(s):
            return [x for x in s.split("\n") if not x.startswith("# date ")]
        old = open(path).read() if os.path.exists(path) else ""
        if strip(old) != strip(text):
            sys.exit("verify_data.tsv differs from the release: run tools/verify/verify_manifest.py")
        print("verify_data.tsv is current")
        return
    open(path, "w").write(text)
    files = [ln.split("\t") for ln in lines if ln.startswith("F")]
    uniq = {f[3]: int(f[2]) for f in files}
    print(f"{path}: {len(files)} files ({sum(int(f[2]) for f in files) / 1e6:.1f} MB; "
          f"{sum(uniq.values()) / 1e6:.1f} MB to download: same content once), {len(lines) - len(files)} links")


if __name__ == "__main__":
    main()
