#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/colab/drive_data.py offline: SHA256SUMS grouping, the part-by-part check, the sync plan, and fetch() with
a fake rclone (a local directory as the Drive folder): Drive tars checked and unpacked in order, stale or corrupt
ones and those missing from the manifest taken from the release fallback."""
import hashlib
import io
import json
import os
import subprocess
import sys
import tarfile
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools", "colab"))
import drive_data as dd  # noqa: E402

FAKE_RCLONE = r"""#!/bin/sh
# --config FILE first (as drive_data.py passes it), then: cat REMOTE:PATH | copyto REMOTE:PATH LOCAL [flags]
[ "$1" = --config ] && { [ -f "$2" ] || exit 9; shift 2; }
root=$FAKE_DRIVE
p() { echo "$root/${1#*:cppwrf-data/}"; }
case $1 in
  cat) exec cat "$(p "$2")" ;;
  copyto) cp "$(p "$2")" "$3" ;;
  *) exit 7 ;;
esac
"""


def make_tar(members):
    b = io.BytesIO()
    with tarfile.open(fileobj=b, mode="w") as t:
        for name, data in members.items():
            i = tarfile.TarInfo(name)
            i.size = len(data)
            t.addfile(i, io.BytesIO(data))
    return b.getvalue()


def split(name, data, part):
    """release assets of a tar cut into PART-byte pieces: ({asset: bytes}, SHA256SUMS lines)"""
    assets = {f"{name}.part{k:03d}": data[i:i + part] for k, i in enumerate(range(0, len(data), part))}
    return assets, "".join(f"{hashlib.sha256(v).hexdigest()}  {a}\n" for a, v in assets.items())


class Units(unittest.TestCase):
    def test_parse_sums_orders_parts_and_keeps_whole_assets(self):
        s = dd.parse_sums("bb  x.tar.part001\naa  x.tar.part000\ncc  x.tar.links\ndd  SHA256SUMS\n")
        self.assertEqual(s["x.tar"], [("x.tar.part000", "aa"), ("x.tar.part001", "bb")])
        self.assertEqual(s["x.tar.links"], [("x.tar.links", "cc")])

    def test_segments_match_the_release_parts(self):
        data = os.urandom(10_000)
        for part in (1000, 4096, 10_000, 3333):
            _, sums = split("t.tar", data, part)
            parts = dd.parse_sums(sums)["t.tar"]
            s = dd.Segments(part)
            for i in range(0, len(data), 777):  # chunks that do not line up with the parts
                s.update(data[i:i + 777])
            self.assertTrue(s.matches(parts), part)
            self.assertTrue(s.matches(parts), "finish() is idempotent")
            self.assertEqual(s.whole.hexdigest(), hashlib.sha256(data).hexdigest())
            bad = dd.Segments(part)
            bad.update(data[:-1] + bytes([data[-1] ^ 1]))
            self.assertFalse(bad.matches(parts))
            short = dd.Segments(part)
            short.update(data[:-part])
            self.assertFalse(short.matches(parts))

    def test_plan(self):
        sums = dd.parse_sums("aa  a.tar.part000\nbb  a.tar.part001\ncc  b.tar.part000\ndd  c.tar.part000\n"
                             "ee  d.tar.part000\n")
        sizes = {"a.tar.part000": 10, "a.tar.part001": 5, "b.tar.part000": 7, "c.tar.part000": 3,
                 "d.tar.part000": 4}
        listing = {"a.tar": (15, "m1"), "b.tar": (7, "m2"), "c.tar": (9, "m3"), "d.tar": (4, "m4")}
        manifest = {"a.tar": dict(name="a.tar", bytes="15", parts_digest=dd.digest(sums["a.tar"]), drive_md5="m1"),
                    "d.tar": dict(name="d.tar", bytes="4", parts_digest="old", drive_md5="m4")}
        acts = {f: act for f, _, _, _, act in dd.plan(sums, sizes, listing, manifest)}
        # a: checked before; b: same size, never checked; c: other size; d: an older release version
        self.assertEqual(acts, {"a.tar": "ok", "b.tar": "verify", "c.tar": "copy", "d.tar": "verify"})
        pb = {f: p for f, _, _, p, _ in dd.plan(sums, sizes, listing, manifest)}
        self.assertEqual(pb["a.tar"], 10)

    def test_manifest_round_trip(self):
        m = {"a.tar": dict(name="a.tar", bytes=1, part_bytes=1, parts_digest="d", drive_md5="m", sha256="s",
                           checked_utc="t", how="copied")}
        back = dd.read_manifest(dd.write_manifest(m))
        self.assertEqual(back["a.tar"]["how"], "copied")
        self.assertEqual(back["a.tar"]["bytes"], "1")

    def test_release_urls_and_merge_sums_first_release_wins(self):
        self.assertEqual(dd.release_urls("https://example/dl/data-v1", "data-v3,data-v4,data-v3,data-v1"),
                         [("data-v1", "https://example/dl/data-v1"), ("data-v3", "https://example/dl/data-v3"),
                          ("data-v4", "https://example/dl/data-v4")])
        self.assertEqual(dd.release_urls("https://example/dl/data-v1", ""),
                         [("data-v1", "https://example/dl/data-v1")])
        v1 = "aa  a.tar.part000\nbb  both.tar.part000\n"
        v3 = "cc  both.tar.part000\ndd  both.tar.part001\nee  both.tar.links\nff  b.tar.part000\n11  b.tar.links\n"
        text, sums, urls = dd.merge_sums([("u/data-v1", v1), ("u/data-v3", v3)])
        self.assertEqual(dd.parse_sums(text), sums)
        self.assertEqual(sums["both.tar"], [("both.tar.part000", "bb")])
        self.assertNotIn("both.tar.links", sums)
        self.assertEqual(sums["b.tar"], [("b.tar.part000", "ff")])
        self.assertEqual(sums["b.tar.links"], [("b.tar.links", "11")])
        self.assertEqual(urls, {"a.tar": "u/data-v1", "both.tar": "u/data-v1",
                                "b.tar": "u/data-v3", "b.tar.links": "u/data-v3"})
        # Packs layout primary release (LAYOUT) ignores extra releases.
        _, packs_sums, _ = dd.merge_sums([("u/data-v2", "aa  LAYOUT\nbb  p0.tar.part000\n"), ("u/data-v3", v3)])
        self.assertNotIn("b.tar", packs_sums)

    def test_fetch_release_sums_and_multi_asset_sizes_skip_absent(self):
        files = {"u/data-v1/SHA256SUMS": "aa  a.tar.part000\n", "u/data-v3/SHA256SUMS": "bb  b.tar.part000\n"}
        _, sums, urls, present = dd.fetch_release_sums("u/data-v1", "data-v3,data-v99",
                                                       lambda u, req: files.get(u))
        self.assertEqual(present, ["data-v1", "data-v3"])
        self.assertEqual(urls, {"a.tar": "u/data-v1", "b.tar": "u/data-v3"})
        self.assertIn("b.tar", sums)
        apis = {"api/data-v1": {"a.tar.part000": 10, "both.tar.part000": 11},
                "api/data-v3": {"both.tar.part000": 99, "b.tar.part000": 20}}
        sizes = dd.multi_asset_sizes("api/data-v1", "data-v3,data-v99", present, lambda a: apis[a])
        self.assertEqual(sizes, {"a.tar.part000": 10, "both.tar.part000": 11, "b.tar.part000": 20})


class Fetch(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="drive_data_test.")
        d = self.tmp.name
        self.drive, self.dest, self.work = (os.path.join(d, x) for x in ("drive", "dest", "work"))
        for x in (self.drive, self.dest, os.path.join(d, "bin")):
            os.makedirs(x)
        rc = os.path.join(d, "bin", "rclone")
        with open(rc, "w") as f:
            f.write(FAKE_RCLONE)
        os.chmod(rc, 0o755)
        self.conf = os.path.join(d, "rclone.conf")
        open(self.conf, "w").close()
        self.env = {"PATH": os.path.join(d, "bin") + os.pathsep + os.environ["PATH"], "FAKE_DRIVE": self.drive}
        self.old = {k: os.environ.get(k) for k in self.env}
        os.environ.update(self.env)

    def tearDown(self):
        for k, v in self.old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        self.tmp.cleanup()

    def put(self, name, data):
        with open(os.path.join(self.drive, name), "wb") as f:
            f.write(data)

    def test_drive_check_order_and_fallback(self):
        part = 4096
        tars = {
            "a.tar": make_tar({"x/f1": b"a1" * 3000, "x/shared": b"from a"}),
            "b.tar": make_tar({"x/f2": b"b2" * 5000, "x/shared": b"from b"}),   # later tar wins
            "c.tar": make_tar({"x/f3": b"c3" * 100}),     # on Drive but corrupt
            "d.tar": make_tar({"x/f4": b"d4" * 100}),     # not in the manifest
            "e.tar": make_tar({"x/f5": b"e5" * 100}),     # manifest from an older release
        }
        links = make_tar({"x/f1.lnk": b"link"})
        sums, manifest = "", {}
        for name, data in tars.items():
            _, s = split(name, data, part)
            sums += s
        sums += f"{hashlib.sha256(links).hexdigest()}  a.tar.links\n"
        groups = dd.parse_sums(sums)
        for name, data in list(tars.items()) + [("a.tar.links", links)]:
            stored = data if name != "c.tar" else data[:-1] + b"\x01"
            self.put(name, stored)
            if name == "d.tar":
                continue
            manifest[name] = dict(name=name, bytes=len(stored), part_bytes=part if name.endswith(".tar") else len(data),
                                  parts_digest=dd.digest(groups[name]) if name != "e.tar" else "older",
                                  drive_md5="-", sha256="-", checked_utc="-", how="copied")
        self.put(dd.MANIFEST, dd.write_manifest(manifest).encode())
        fell = []

        def fallback(t):
            fell.append(t)
            with tarfile.open(fileobj=io.BytesIO(tars[t])) as tf:
                tf.extractall(self.dest)

        with open(os.path.join(self.tmp.name, "log"), "w") as log:
            res = dd.fetch(list(tars), self.dest, self.work, self.conf, sums, fallback, log, par=2)
        self.assertEqual(fell, ["c.tar", "d.tar", "e.tar"])
        self.assertEqual({k: v[0] for k, v in res.items()},
                         {"a.tar": "drive", "b.tar": "drive", "c.tar": "release", "d.tar": "release",
                          "e.tar": "release", "a.tar.links": "drive"})
        def rd(p):
            with open(os.path.join(self.dest, p), "rb") as f:
                return f.read()
        self.assertEqual(rd("x/shared"), b"from b")
        self.assertEqual(rd("x/f1.lnk"), b"link")
        for f, t in (("x/f1", "a.tar"), ("x/f3", "c.tar"), ("x/f5", "e.tar")):
            self.assertTrue(os.path.exists(os.path.join(self.dest, f)), f)
        self.assertEqual(os.listdir(self.work), [], "the downloaded tars are deleted after unpacking")

    def test_no_config_means_release(self):
        data = make_tar({"y": b"1"})
        _, sums = split("a.tar", data, 512)
        self.put("a.tar", data)
        fell = []
        with open(os.path.join(self.tmp.name, "log"), "w") as log:
            dd.fetch(["a.tar"], self.dest, self.work, os.path.join(self.tmp.name, "missing.conf"), sums,
                     fell.append, log)
        self.assertEqual(fell, ["a.tar"])

    def test_unknown_tar_fails(self):
        with open(os.path.join(self.tmp.name, "log"), "w") as log, self.assertRaises(RuntimeError):
            dd.fetch(["zz.tar"], self.dest, self.work, self.conf, "", lambda t: None, log)


class SyncMultiRelease(unittest.TestCase):
    def test_sync_fetches_v1_and_v3_with_first_release_wins_and_sha_check(self):
        part = 2048
        v1_tar = make_tar({"v1/f": b"v1" * 1500})
        both_v1 = make_tar({"both/f": b"from-v1"})
        both_v3 = make_tar({"both/f": b"from-v3" * 800})
        v3_tar = make_tar({"v3/f": b"v3" * 1800})
        v3_links = make_tar({"v3/lnk": b"lnk"})
        v1_assets, v1_sums = {}, ""
        for name, data in (("v1.tar", v1_tar), ("both.tar", both_v1)):
            a, s = split(name, data, part)
            v1_assets.update(a)
            v1_sums += s
        v3_assets, v3_sums = {}, ""
        for name, data in (("both.tar", both_v3), ("v3.tar", v3_tar)):
            a, s = split(name, data, part)
            v3_assets.update(a)
            v3_sums += s
        v3_assets["v3.tar.links"] = v3_links
        v3_sums += f"{hashlib.sha256(v3_links).hexdigest()}  v3.tar.links\n"
        routes = {"/dl/data-v1/SHA256SUMS": v1_sums.encode(), "/dl/data-v3/SHA256SUMS": v3_sums.encode()}
        for k, v in v1_assets.items():
            routes[f"/dl/data-v1/{k}"] = v
        for k, v in v3_assets.items():
            routes[f"/dl/data-v3/{k}"] = v

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                host = f"http://127.0.0.1:{self.server.server_port}"
                if self.path == "/api/data-v1":
                    body = json.dumps({"assets_url": f"{host}/api/assets/data-v1"}).encode()
                elif self.path == "/api/data-v3":
                    body = json.dumps({"assets_url": f"{host}/api/assets/data-v3"}).encode()
                elif self.path.startswith("/api/assets/data-v1"):
                    body = json.dumps([{"name": k, "size": len(v)} for k, v in v1_assets.items()]).encode()
                elif self.path.startswith("/api/assets/data-v3"):
                    body = json.dumps([{"name": k, "size": len(v)} for k, v in v3_assets.items()]).encode()
                elif self.path in routes:
                    body = routes[self.path]
                else:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        self.addCleanup(srv.shutdown)
        self.addCleanup(srv.server_close)
        base = f"http://127.0.0.1:{srv.server_port}"
        fake_rclone = r"""#!/usr/bin/env python3
import hashlib, json, os, shutil, sys
args = sys.argv[1:]
if args[:1] == ["--config"]:
    args = args[2:]
cmd = args[0]
root = os.environ["FAKE_DRIVE"]
def path_of(spec):
    return os.path.join(root, spec.split(":cppwrf-data/", 1)[1])
if cmd == "mkdir":
    os.makedirs(root, exist_ok=True)
elif cmd == "lsjson":
    out = []
    for n in sorted(os.listdir(root)):
        p = os.path.join(root, n)
        if os.path.isfile(p):
            out.append({"Name": n, "Size": os.path.getsize(p),
                        "Hashes": {"md5": hashlib.md5(open(p, "rb").read()).hexdigest()}})
    print(json.dumps(out))
elif cmd == "cat":
    sys.stdout.buffer.write(open(path_of(args[1]), "rb").read())
elif cmd == "rcat":
    p = path_of(args[1])
    with open(p, "wb") as f:
        shutil.copyfileobj(sys.stdin.buffer, f)
elif cmd == "md5sum":
    p = path_of(args[1])
    print(f"{hashlib.md5(open(p, 'rb').read()).hexdigest()}  {os.path.basename(p)}")
elif cmd == "moveto":
    os.replace(path_of(args[1]), path_of(args[2]))
elif cmd == "deletefile":
    p = path_of(args[1])
    if os.path.exists(p):
        os.remove(p)
else:
    sys.exit(7)
"""
        with tempfile.TemporaryDirectory(prefix="drive_sync_multi.") as d:
            drive, bindir = os.path.join(d, "drive"), os.path.join(d, "bin")
            os.makedirs(drive)
            os.makedirs(bindir)
            rc = os.path.join(bindir, "rclone")
            with open(rc, "w") as f:
                f.write(fake_rclone)
            os.chmod(rc, 0o755)
            env = dict(os.environ, PATH=bindir + os.pathsep + os.environ["PATH"], FAKE_DRIVE=drive)
            r = subprocess.run([sys.executable, "-B", os.path.join(REPO, "tools", "colab", "drive_data.py"), "sync",
                                "--url", f"{base}/dl/data-v1", "--api", f"{base}/api/data-v1",
                                "--extra-tags", "data-v3,data-v99", "--par", "2", "--tries", "1"],
                               capture_output=True, text=True, env=env)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            self.assertIn("RELEASE data-v99 absent", r.stdout)
            for name, expect in (("v1.tar", v1_tar), ("both.tar", both_v1), ("v3.tar", v3_tar),
                                 ("v3.tar.links", v3_links)):
                with open(os.path.join(drive, name), "rb") as f:
                    self.assertEqual(f.read(), expect, name)
            with open(os.path.join(drive, dd.MANIFEST)) as f:
                manifest = dd.read_manifest(f.read())
            self.assertEqual(set(manifest), {"v1.tar", "both.tar", "v3.tar", "v3.tar.links"})
            # Second check sees all 4 files ok (nothing to copy or verify).
            r2 = subprocess.run([sys.executable, "-B", os.path.join(REPO, "tools", "colab", "drive_data.py"), "check",
                                 "--url", f"{base}/dl/data-v1", "--api", f"{base}/api/data-v1",
                                 "--extra-tags", "data-v3,data-v99"], capture_output=True, text=True, env=env)
            self.assertEqual(r2.returncode, 0, r2.stdout + r2.stderr)
            self.assertIn("4 files: ok 4, verify 0", r2.stdout)


class ColabRun(unittest.TestCase):
    def test_data_source_values(self):
        run = os.path.join(REPO, "tools", "colab", "colab_run.sh")
        r = subprocess.run(["bash", run, "--data-source", "bogus"], capture_output=True, text=True, timeout=60,
                           env={k: v for k, v in os.environ.items() if not k.startswith("CPPWRF_COLAB")})
        self.assertEqual(r.returncode, 2)
        self.assertIn("--data-source drive|release", r.stdout)


if __name__ == "__main__":
    unittest.main()
