#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline tests of multi-release (data-v1, then data-v3, ...) tar fetching across Kaggle, Colab, AMD and bench tools:
- first release listing a tar wins (even when a later release lists the same tar with more parts or a .links asset);
- tars (whole or multi-part) and their .links tars in data-v3 resolve from data-v3;
- an absent extra release (HTTP 404) is skipped rather than failing;
- DATA_EXTRA_TAGS="" / --extra-tags "" restricts lookup to data-v1 only;
- a corrupt part or corrupt .links asset fails the SHA-256 check and is refused without unpacking.
No external network, no GPU, no root."""
import hashlib
import io
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "kaggle"))
sys.path.insert(0, str(REPO / "tools" / "colab"))
import kaggle_proof as kg_proof  # noqa: E402
import remote_job  # noqa: E402


def make_tar(members):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w") as tf:
        for name, data in members.items():
            ti = tarfile.TarInfo(name)
            ti.size = len(data)
            tf.addfile(ti, io.BytesIO(data))
    return buf.getvalue()


def split_tar(name, data, part_bytes=1536):
    assets = {f"{name}.part{i:03d}": data[o:o + part_bytes] for i, o in enumerate(range(0, len(data), part_bytes))}
    sums = "".join(f"{hashlib.sha256(v).hexdigest()}  {k}\n" for k, v in assets.items())
    return assets, sums


def extract_bash_span(path, start_marker, end_marker):
    text = Path(path).read_text()
    i = text.index(start_marker)
    j = text.index(end_marker, i) + len(end_marker)
    return text[i:j]


class MockReleases:
    """Local HTTP server mimicking GitHub release downloads for data-v1 and data-v3 (data-v99 returns 404)."""

    def __init__(self):
        self.routes = {}
        self.blobs = {}
        v1_only = make_tar({"wrf_runs/v1/f.txt": b"from-v1" * 400})
        v1_links = make_tar({"wrf_runs/v1/link.txt": b"v1-link"})
        both_v1 = make_tar({"wrf_runs/both/which.txt": b"v1-wins"})
        both_v3 = make_tar({"wrf_runs/both/which.txt": b"v3-loses" * 400})
        both_v3_links = make_tar({"wrf_runs/both/v3_only_link.txt": b"should-not-unpack"})
        v3_only = make_tar({"wrf_runs/v3/f.txt": b"from-v3" * 400})
        v3_links = make_tar({"wrf_runs/v3/link.txt": b"v3-link"})
        v05_links = make_tar({"wrf_runs/v05/link.txt": b"v05-link"})
        bad_sha = make_tar({"wrf_runs/bad/f.txt": b"bad-sha" * 400})
        bad_links_tar = make_tar({"wrf_runs/badl/f.txt": b"good-tar"})
        bad_links = make_tar({"wrf_runs/badl/link.txt": b"corrupt-link"})
        fp2_tar = make_tar({"wrf_runs/fp2/f.txt": b"fp2"})
        n3_tar = make_tar({"wrf_runs/n3/f.txt": b"n3"})

        self.blobs = {
            "v1_only.tar": v1_only, "v1_only.tar.links": v1_links,
            "both_v1.tar": both_v1, "v3_only.tar": v3_only, "v3_only.tar.links": v3_links,
        }

        v1_sums = ""
        for name, blob, psize in (("v1_only.tar", v1_only, 1536), ("both.tar", both_v1, 20000),
                                  ("fp2_data.tar", fp2_tar, 20000)):
            assets, sums = split_tar(name, blob, psize)
            v1_sums += sums
            for k, v in assets.items():
                self.routes[f"/data-v1/{k}"] = v
        for name, blob in (("v1_only.tar.links", v1_links), ("v05_files_data.tar.links", v05_links)):
            v1_sums += f"{hashlib.sha256(blob).hexdigest()}  {name}\n"
            self.routes[f"/data-v1/{name}"] = blob
        self.routes["/data-v1/SHA256SUMS"] = v1_sums.encode()

        v3_sums = ""
        for name, blob, psize in (("both.tar", both_v3, 1536), ("v3_only.tar", v3_only, 1536),
                                  ("bad_sha.tar", bad_sha, 1536), ("bad_links.tar", bad_links_tar, 20000),
                                  ("n3_data.tar", n3_tar, 20000)):
            assets, sums = split_tar(name, blob, psize)
            v3_sums += sums
            for k, v in assets.items():
                self.routes[f"/data-v3/{k}"] = v
        # Corrupt part001 of bad_sha.tar on the wire (SHA256SUMS keeps the valid digest).
        self.routes["/data-v3/bad_sha.tar.part001"] = b"corrupted bytes!"
        for name, blob in (("both.tar.links", both_v3_links), ("v3_only.tar.links", v3_links),
                           ("bad_links.tar.links", bad_links)):
            v3_sums += f"{hashlib.sha256(blob).hexdigest()}  {name}\n"
            self.routes[f"/data-v3/{name}"] = blob
        self.routes["/data-v3/bad_links.tar.links"] = b"corrupted links!"
        self.routes["/data-v3/SHA256SUMS"] = v3_sums.encode()

        routes = self.routes

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path not in routes:
                    self.send_response(404)
                    self.end_headers()
                    return
                body = routes[self.path]
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.thread = threading.Thread(target=self.srv.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.srv.server_port}"

    def close(self):
        self.srv.shutdown()
        self.srv.server_close()


class MultiReleaseFetchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mock = MockReleases()

    @classmethod
    def tearDownClass(cls):
        cls.mock.close()

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=os.environ.get("CPPWRF_TEST_DIR"))
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)

    def test_kaggle_proof_overlapping_tar_different_part_counts(self):
        v1, v3 = self.tmp / "v1", self.tmp / "v3"
        v1.mkdir()
        v3.mkdir()
        d1, d3 = "a" * 64, "b" * 64
        (v1 / "TARS.txt").write_text(f"both.tar 1000 {d1} 1\n")
        (v1 / "SHA256SUMS").write_text(f"{d1}  both.tar.part000\n")
        (v1 / "INDEX.tsv").write_text("")
        (v3 / "TARS.txt").write_text(f"both.tar 2000 {d3} 2\nnew_v3.tar 3000 {d3} 2\n")
        (v3 / "SHA256SUMS").write_text(
            f"{d3}  both.tar.part000\n{d3}  both.tar.part001\n{d3}  both.tar.links\n"
            f"{d3}  new_v3.tar.part000\n{d3}  new_v3.tar.part001\n{d3}  new_v3.tar.links\n"
        )
        (v3 / "INDEX.tsv").write_text("")
        rel = kg_proof.ReleaseData(v1, self.tmp, [("data-v3", v3)])
        both = rel.tar("both.tar")
        self.assertEqual(both["url"], kg_proof.DATA_URL)
        self.assertEqual(both["assets"], [["both.tar.part000", d1]])
        self.assertIsNone(both["links"])
        v3s = rel.tar("new_v3.tar")
        self.assertEqual(v3s["url"], f"{kg_proof.DATA_RELEASES}/data-v3")
        self.assertEqual(v3s["links"], ["new_v3.tar.links", d3])

    def test_kaggle_kg_body_sh(self):
        fn = extract_bash_span(REPO / "tools/kaggle/kg_body.sh", "gh_load_sums() {",
                               'echo "DATA_TOTAL $((SECONDS - ${T0:-$SECONDS})) s"\n}')
        w = self.tmp / "kg"
        script = f"""set -u
W={w}
DATA_TAG=data-v1
DATA_EXTRA_TAGS=data-v3,data-v99
DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG
DATA=v1_only.tar,both.tar,v3_only.tar
KG_RETRY_SLEEP=0
{fn}
fetch_data
"""
        r = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertNotIn("DATA_FAILED", r.stdout)
        self.assertIn("RELEASE data-v99 absent", r.stdout)
        self.assertIn("LINKS v3_only.tar.links", r.stdout)
        self.assertEqual((w / "data/wrf_runs/v1/f.txt").read_bytes(), b"from-v1" * 400)
        self.assertEqual((w / "data/wrf_runs/v1/link.txt").read_bytes(), b"v1-link")
        self.assertEqual((w / "data/wrf_runs/both/which.txt").read_bytes(), b"v1-wins")
        self.assertFalse((w / "data/wrf_runs/both/v3_only_link.txt").exists())
        self.assertEqual((w / "data/wrf_runs/v3/f.txt").read_bytes(), b"from-v3" * 400)
        self.assertEqual((w / "data/wrf_runs/v3/link.txt").read_bytes(), b"v3-link")

        # Empty DATA_EXTRA_TAGS -> data-v1 only: data-v3 tar is not found.
        w2 = self.tmp / "kg_v1only"
        r2 = subprocess.run(["bash", "-c", f"W={w2}\nDATA_TAG=data-v1\nDATA_EXTRA_TAGS=\n"
                             f"DATA_URL_BASE={self.mock.base}\nGH=$DATA_URL_BASE/$DATA_TAG\nDATA=v3_only.tar\n"
                             f"KG_RETRY_SLEEP=0\n{fn}\nfetch_data\n"], capture_output=True, text=True)
        self.assertIn("DATA_FAILED v3_only.tar", r2.stdout)

        # Corrupt data-v3 part and corrupt .links fail SHA-256 check and do not unpack.
        w3 = self.tmp / "kg_bad"
        r3 = subprocess.run(["bash", "-c", f"W={w3}\nDATA_TAG=data-v1\nDATA_EXTRA_TAGS=data-v3\n"
                             f"DATA_URL_BASE={self.mock.base}\nGH=$DATA_URL_BASE/$DATA_TAG\n"
                             f"DATA=bad_sha.tar,bad_links.tar\nKG_RETRY_SLEEP=0\n{fn}\nfetch_data\n"],
                            capture_output=True, text=True)
        self.assertIn("DATA_FAILED bad_sha.tar (bad_sha.tar.part001)", r3.stdout)
        self.assertFalse((w3 / "data/wrf_runs/bad/f.txt").exists())
        self.assertTrue((w3 / "data/wrf_runs/badl/f.txt").exists())
        self.assertIn("DATA_FAILED bad_links.tar.links", r3.stdout)
        self.assertFalse((w3 / "data/wrf_runs/badl/link.txt").exists())

    def test_colab_remote_job_release_and_drive_fallback(self):
        dest = self.tmp / "rj_data"
        job = self.tmp / "rj_job"
        dest.mkdir()
        job.mkdir()
        with patch.object(remote_job, "R", str(self.tmp)), patch.object(remote_job, "JOB", str(job)), \
                patch.object(remote_job.time, "sleep"):
            remote_job.fetch_release_data(["v1_only.tar", "both.tar", "v3_only.tar"],
                                          f"{self.mock.base}/data-v1", str(dest), "setup.log",
                                          extra_tags="data-v3,data-v99")
            self.assertEqual((dest / "wrf_runs/v1/f.txt").read_bytes(), b"from-v1" * 400)
            self.assertEqual((dest / "wrf_runs/v1/link.txt").read_bytes(), b"v1-link")
            self.assertEqual((dest / "wrf_runs/both/which.txt").read_bytes(), b"v1-wins")
            self.assertFalse((dest / "wrf_runs/both/v3_only_link.txt").exists())
            self.assertEqual((dest / "wrf_runs/v3/f.txt").read_bytes(), b"from-v3" * 400)
            self.assertEqual((dest / "wrf_runs/v3/link.txt").read_bytes(), b"v3-link")
            self.assertIn("RELEASE data-v99 absent", (job / "setup.log").read_text())

            with self.assertRaisesRegex(RuntimeError, "DATA_FAILED v3_only.tar: not in SHA256SUMS"):
                remote_job.fetch_release_data(["v3_only.tar"], f"{self.mock.base}/data-v1", str(dest), "setup.log",
                                              extra_tags="")

            dest_bad = self.tmp / "rj_bad"
            dest_bad.mkdir()
            with self.assertRaisesRegex(RuntimeError, r"DATA_FAILED bad_sha\.tar\.part001"):
                remote_job.fetch_release_data(["bad_sha.tar"], f"{self.mock.base}/data-v1", str(dest_bad), "setup.log",
                                              extra_tags="data-v3")
            bad_out = dest_bad / "wrf_runs/bad/f.txt"
            self.assertTrue(not bad_out.exists() or bad_out.read_bytes() != b"bad-sha" * 400)
            with self.assertRaisesRegex(RuntimeError, r"DATA_FAILED bad_links\.tar\.links"):
                remote_job.fetch_release_data(["bad_links.tar"], f"{self.mock.base}/data-v1", str(dest_bad),
                                              "setup.log", extra_tags="data-v3")
            self.assertFalse((dest_bad / "wrf_runs/badl/link.txt").exists())

            # Drive mode: v1_only.tar on Drive (verified), v3_only.tar missing from Drive -> fallback to data-v3.
            drive = self.tmp / "drive"
            bindir = self.tmp / "bin"
            dest_d = self.tmp / "rj_drive_data"
            for d in (drive, bindir, dest_d):
                d.mkdir()
            (self.tmp / "rclone.conf").write_text("")
            (drive / "v1_only.tar").write_bytes(self.mock.blobs["v1_only.tar"])
            import drive_data as dd
            v1_parts = dd.parse_sums(self.mock.routes["/data-v1/SHA256SUMS"].decode())["v1_only.tar"]
            (drive / dd.MANIFEST).write_text(dd.write_manifest({
                "v1_only.tar": dict(name="v1_only.tar", bytes=len(self.mock.blobs["v1_only.tar"]), part_bytes=1536,
                                    parts_digest=dd.digest(v1_parts), drive_md5="-", sha256="-", checked_utc="-",
                                    how="copied")
            }))
            rc = bindir / "rclone"
            rc.write_text('#!/bin/sh\n[ "$1" = --config ] && shift 2\n'
                          'p="$FAKE_DRIVE/${2#*:cppwrf-data/}"\n'
                          'case $1 in cat) exec cat "$p" ;; copyto) cp "$p" "$3" ;; *) exit 7 ;; esac\n')
            rc.chmod(0o755)
            with patch.dict(os.environ, {"PATH": f"{bindir}:{os.environ['PATH']}", "FAKE_DRIVE": str(drive)}):
                got = remote_job.fetch_drive_data(["v1_only.tar", "v3_only.tar"], f"{self.mock.base}/data-v1",
                                                  str(dest_d), "drive.log", extra_tags="data-v3,data-v99")
            self.assertEqual({k: v[0] for k, v in got.items()},
                             {"v1_only.tar": "drive", "v3_only.tar": "release",
                              "v1_only.tar.links": "release", "v3_only.tar.links": "release"})
            self.assertEqual((dest_d / "wrf_runs/v3/f.txt").read_bytes(), b"from-v3" * 400)
            self.assertEqual((dest_d / "wrf_runs/v3/link.txt").read_bytes(), b"v3-link")

    def test_colab_remote_chroot_job_sh(self):
        fn = extract_bash_span(REPO / "tools/colab/remote_chroot_job.sh", "gh_load_sums() {",
                               '    cat "$T/parts/$p"; rm -f "$T/parts/$p"\n  done\n}')
        links_block = extract_bash_span(REPO / "tools/colab/remote_chroot_job.sh", 'if [ -s "$C/SHA256SUMS" ]; then',
                                        '    else echo "DATA_FAILED $t.links" >> "$C/setup.out"; fi\n  done\nfi')
        c, t, j = self.tmp / "ch_c", self.tmp / "ch_t", self.tmp / "ch_j"
        (j / "data").mkdir(parents=True)
        c.mkdir()
        t.mkdir()
        script = f"""set -u
C={c} T={t} J={j}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3,data-v99 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG
DATA=v1_only.tar,both.tar,v3_only.tar
GH_RETRY_SLEEP=0
: > "$C/setup.out"; : > "$C/data.txt"
{fn}
for tarname in ${{DATA//,/ }}; do
  gh_has "$tarname" || {{ echo "MISSING $tarname"; exit 1; }}
  ( set -o pipefail; gh_cat "$tarname" | tar xf - -C "$J/data" ) || {{ echo "UNPACK $tarname"; exit 1; }}
done
{links_block}
! gh_has missing.tar
"""
        r = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual((c / "setup.out").read_text(), "")
        self.assertIn("RELEASE data-v99 absent", (c / "gh.log").read_text())
        self.assertEqual((j / "data/wrf_runs/both/which.txt").read_bytes(), b"v1-wins")
        self.assertFalse((j / "data/wrf_runs/both/v3_only_link.txt").exists())
        self.assertEqual((j / "data/wrf_runs/v3/f.txt").read_bytes(), b"from-v3" * 400)
        self.assertEqual((j / "data/wrf_runs/v3/link.txt").read_bytes(), b"v3-link")

        # Corrupt data-v3 part rejected.
        c2, t2, j2 = self.tmp / "ch_c2", self.tmp / "ch_t2", self.tmp / "ch_j2"
        (j2 / "data").mkdir(parents=True)
        c2.mkdir()
        t2.mkdir()
        r2 = subprocess.run(["bash", "-c", f"""set -u
C={c2} T={t2} J={j2}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG GH_RETRY_SLEEP=0
{fn}
gh_has bad_sha.tar && ( set -o pipefail; gh_cat bad_sha.tar | tar xf - -C "$J/data" )
"""], capture_output=True, text=True)
        self.assertNotEqual(r2.returncode, 0)
        self.assertIn("PART_FAILED bad_sha.tar.part001", (c2 / "fetch_bad_sha.tar.log").read_text())
        bad_out = j2 / "data/wrf_runs/bad/f.txt"
        self.assertTrue(not bad_out.exists() or bad_out.read_bytes() != b"bad-sha" * 400)
        r3 = subprocess.run(["bash", "-c", f"""set -u
C={c2} T={t2} J={j2}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG GH_RETRY_SLEEP=0
{fn}
gh_has bad_links.tar.links && ( set -o pipefail; gh_cat bad_links.tar.links | tar xf - -C "$J/data" )
"""], capture_output=True, text=True)
        self.assertNotEqual(r3.returncode, 0)
        self.assertFalse((j2 / "data/wrf_runs/badl/link.txt").exists())

    def test_colab_wrfref_dry_run_multi_release(self):
        refs = self.tmp / "refs.txt"
        refs.write_text("X1 run_P1_r8 wrf_r8.exe physics.mp_physics=6\n")
        bindir = self.tmp / "wrfref_bin"
        bindir.mkdir()
        rc = bindir / "rclone"
        rc.write_text("#!/bin/sh\nexit 0\n")
        rc.chmod(0o755)
        env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}",
                   DATA_URL_BASE=self.mock.base, DATA_EXTRA_TAGS="data-v3,data-v99", CPPWRF_GCP_BUCKET="")
        r = subprocess.run(["bash", str(REPO / "tools/colab/colab_wrfref.sh"), str(refs),
                            "--data", "v1_only.tar,both.tar,v3_only.tar", "--dry-run"],
                           capture_output=True, text=True, env=env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("v1_only.tar: the GitHub release (data-v1)", r.stdout)
        self.assertIn("both.tar: the GitHub release (data-v1)", r.stdout)
        self.assertIn("v3_only.tar: the GitHub release (data-v3)", r.stdout)
        # With DATA_EXTRA_TAGS='', data-v3 tar is NOT FOUND and exit is 1.
        r2 = subprocess.run(["bash", str(REPO / "tools/colab/colab_wrfref.sh"), str(refs),
                             "--data", "v3_only.tar", "--dry-run"],
                            capture_output=True, text=True, env=dict(env, DATA_EXTRA_TAGS=""))
        self.assertEqual(r2.returncode, 1)
        self.assertIn("v3_only.tar: NOT FOUND", r2.stdout)

    def test_amd_run_sh_multi_release_links_and_env(self):
        amd = REPO / "tools/amd/amd_run.sh"
        text = amd.read_text()
        self.assertIn("DATA_REPO=$DATA_REPO DATA_TAG=$DATA_TAG DATA_EXTRA_TAGS=$DATA_EXTRA_TAGS "
                      "DATA_URL_BASE=$DATA_URL_BASE", text)
        fn = extract_bash_span(amd, "load_release_sums() {", '  echo "${u:-$DATA_URL_BASE/$DATA_TAG}"\n}')
        links_loop = extract_bash_span(amd, '  if [ -n "$TARS" ]; then',
                                       '    else echo "DATA_FAILED $t.links" >> "$R/setup.out"; rc=1; fi\n  done')
        v05_block = extract_bash_span(amd, '      if load_release_sums &&',
                                      '      else echo "DATA_FAILED v05_files_data.tar.links" >> "$R/setup.out"; rc=1; fi')
        work = self.tmp / "amd"
        (work / "parts").mkdir(parents=True)
        (work / "data").mkdir()
        (work / "res").mkdir()
        script = f"""set -uo pipefail
WORK={work} D={work}/data R={work}/res
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3,data-v99 DATA_URL_BASE={self.mock.base}
TARS=v1_only.tar,both.tar,v3_only.tar
rc=0
: > "$R/setup.out"; : > "$R/data.txt"
{fn}
{links_loop}
{v05_block}
exit $rc
"""
        r = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual((work / "res/setup.out").read_text(), "")
        self.assertEqual((work / "data/wrf_runs/v1/link.txt").read_bytes(), b"v1-link")
        self.assertFalse((work / "data/wrf_runs/both/v3_only_link.txt").exists())
        self.assertEqual((work / "data/wrf_runs/v3/link.txt").read_bytes(), b"v3-link")
        self.assertEqual((work / "data/wrf_runs/v05/link.txt").read_bytes(), b"v05-link")

        # Corrupt data-v3 .links rejected by sha256sum -c.
        work2 = self.tmp / "amd_bad"
        (work2 / "parts").mkdir(parents=True)
        (work2 / "data").mkdir()
        (work2 / "res").mkdir()
        r2 = subprocess.run(["bash", "-c", f"""set -uo pipefail
WORK={work2} D={work2}/data R={work2}/res
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3 DATA_URL_BASE={self.mock.base}
TARS=bad_links.tar
rc=0
: > "$R/setup.out"
{fn}
{links_loop}
exit $rc
"""], capture_output=True, text=True)
        self.assertEqual(r2.returncode, 1)
        self.assertIn("DATA_FAILED bad_links.tar.links", (work2 / "res/setup.out").read_text())
        self.assertFalse((work2 / "data/wrf_runs/badl/link.txt").exists())

    def test_bench_paper_job_sh(self):
        pj = REPO / "tools/bench/paper_job.sh"
        fn = extract_bash_span(pj, "gh_load_sums() {", '  rm -f "$C/parts/$t.lst"\n  return $rc\n}')
        links_block = extract_bash_span(pj, 'if [ -s "$C/SHA256SUMS" ]; then',
                                        '    else echo "DATA_FAILED $t.links" >> "$C/setup.txt"; fi\n  done\nfi')
        c, j = self.tmp / "pj_c", self.tmp / "pj_j"
        (c / "parts").mkdir(parents=True)
        (j / "data").mkdir(parents=True)
        script = f"""set -u
C={c} J={j}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3,data-v99 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG
DATA=v1_only.tar,both.tar,v3_only.tar
GH_RETRY_SLEEP=0
: > "$C/setup.txt"; : > "$C/data.txt"
{fn}
for t in ${{DATA//,/ }}; do
  gh_tar "$t" || {{ echo "DATA_FAILED $t" >> "$C/setup.txt"; exit 1; }}
done
{links_block}
"""
        r = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual((c / "setup.txt").read_text(), "")
        self.assertIn("RELEASE data-v99 absent", (c / "data.txt").read_text())
        self.assertIn("LINKS v3_only.tar.links", (c / "data.txt").read_text())
        self.assertEqual((j / "data/wrf_runs/both/which.txt").read_bytes(), b"v1-wins")
        self.assertFalse((j / "data/wrf_runs/both/v3_only_link.txt").exists())
        self.assertEqual((j / "data/wrf_runs/v3/f.txt").read_bytes(), b"from-v3" * 400)
        self.assertEqual((j / "data/wrf_runs/v3/link.txt").read_bytes(), b"v3-link")

        # Empty DATA_EXTRA_TAGS rejects data-v3 tar; corrupt data-v3 part fails SHA-256 check.
        c2, j2 = self.tmp / "pj_c2", self.tmp / "pj_j2"
        (c2 / "parts").mkdir(parents=True)
        (j2 / "data").mkdir(parents=True)
        r2 = subprocess.run(["bash", "-c", f"""set -u
C={c2} J={j2}
DATA_TAG=data-v1 DATA_EXTRA_TAGS= DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG GH_RETRY_SLEEP=0
{fn}
gh_tar v3_only.tar
"""], capture_output=True, text=True)
        self.assertNotEqual(r2.returncode, 0)

        c3, j3 = self.tmp / "pj_c3", self.tmp / "pj_j3"
        (c3 / "parts").mkdir(parents=True)
        (j3 / "data").mkdir(parents=True)
        r3 = subprocess.run(["bash", "-c", f"""set -u
C={c3} J={j3}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG GH_RETRY_SLEEP=0
{fn}
gh_tar bad_sha.tar
"""], capture_output=True, text=True)
        self.assertNotEqual(r3.returncode, 0)
        self.assertIn("PART_FAILED bad_sha.tar.part001", (c3 / "fetch_bad_sha.tar.log").read_text())
        bad_out = j3 / "data/wrf_runs/bad/f.txt"
        self.assertTrue(not bad_out.exists() or bad_out.read_bytes() != b"bad-sha" * 400)
        r4 = subprocess.run(["bash", "-c", f"""set -u
C={c3} J={j3}
DATA_TAG=data-v1 DATA_EXTRA_TAGS=data-v3 DATA_URL_BASE={self.mock.base}
GH=$DATA_URL_BASE/$DATA_TAG GH_RETRY_SLEEP=0
{fn}
gh_tar bad_links.tar.links
"""], capture_output=True, text=True)
        self.assertNotEqual(r4.returncode, 0)
        self.assertFalse((j3 / "data/wrf_runs/badl/link.txt").exists())

    def test_bench_colab_paper_dry_run_multi_release(self):
        bindir = self.tmp / "paper_bin"
        bindir.mkdir()
        rc = bindir / "rclone"
        rc.write_text("#!/bin/sh\nexit 0\n")
        rc.chmod(0o755)
        env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}",
                   CPPWRF_SCRATCH=str(self.tmp), DATA_URL_BASE=self.mock.base, DATA_EXTRA_TAGS="data-v3,data-v99")
        r = subprocess.run(["bash", str(REPO / "tools/bench/colab_paper.sh"), "--cases", "C1,C4", "--dry-run"],
                           capture_output=True, text=True, env=env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("fp2_data.tar: the GitHub release (data-v1)", r.stdout)
        self.assertIn("n3_data.tar: the GitHub release (data-v3)", r.stdout)
        r2 = subprocess.run(["bash", str(REPO / "tools/bench/colab_paper.sh"), "--cases", "C1,C4", "--dry-run"],
                            capture_output=True, text=True, env=dict(env, DATA_EXTRA_TAGS=""))
        self.assertEqual(r2.returncode, 0, r2.stdout + r2.stderr)
        self.assertIn("n3_data.tar: NOT FOUND", r2.stdout)


if __name__ == "__main__":
    unittest.main()
