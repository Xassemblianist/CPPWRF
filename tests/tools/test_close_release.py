#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/release/close_release.sh's website step (its embedded Python, run on a tiny site): the ledger figures and
the CUDA sentences of index.html and verification.html from a numbers file; GPU_COMMIT_TEXT (a proof over several
runs / commits) reaches both pages, never "on the release commit itself" (REV181 M2). No network, no git."""
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import unittest

REPO = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = REPO / "tools" / "release" / "close_release.sh"

LEDGER = """<dl>
<dt>CPU CI, full suite</dt> <dd class="fig">1/1<small>jobs</small></dd> <dd class="cond">x</dd>
<dt>CUDA FP64 vs WRF real*8</dt> <dd class="fig">1/1<small>checks</small></dd> <dd class="cond">x</dd>
<dt>CUDA FP32 identity vs WRF real*4</dt> <dd class="fig">1/1<small>checks</small></dd> <dd class="cond">x</dd>
<dt>Fast CUDA FP32 (deprecated)</dt> <dd class="fig">-<small>not run</small></dd> <dd class="cond">x</dd>
</dl>
"""
INDEX = LEDGER + '<p class="note after-ledger">CUDA ran on Old: one GPU, on the release commit itself. ' \
                 '<a href="verification.html">more</a></p>\n'
VERIFICATION = LEDGER + "<dl><dt>GPU</dt><dd>old</dd><dt>Commits</dt><dd>old</dd></dl>\n"
SHA = "bbc1a1eb" + "0" * 32


def site_python():
    text = SCRIPT.read_text()
    at = text.index('python3 - "$WT" ')  # the website step's heredoc
    start = text.index("<<'PY'\n", at) + len("<<'PY'\n")
    return text[start:text.index("\nPY\n", start)]


class CloseReleaseSite(unittest.TestCase):
    def render(self, numbers):
        with tempfile.TemporaryDirectory(dir=os.environ.get("CPPWRF_TEST_DIR")) as d:
            root = pathlib.Path(d)
            (root / "tools").mkdir()
            (root / "tools/sync_chrome.py").write_text('RELEASE = "v1.8.0"\n')
            (root / "README.md").write_text("v1.8.0\n")
            (root / "cite.html").write_text("version  = {1.8.0}\n")
            (root / "index.html").write_text(INDEX)
            (root / "verification.html").write_text(VERIFICATION)
            (root / "numbers.txt").write_text(numbers)
            r = subprocess.run([sys.executable, "-c", site_python(), str(root), "1.8.1", SHA, "", "2026-12-07",
                                str(root / "numbers.txt")], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            return (root / "index.html").read_text(), (root / "verification.html").read_text()

    BASE = "CPU_JOBS=5/5\nCUDA_FP64=695/695\nFP32_ID=248/248\nCI_TEXT=pipeline 1\nGPU_HOST=Colab\n"

    def note(self, index):
        return re.search(r'<p class="note after-ledger">(.*?) <a href', index, re.S).group(1)

    def test_one_commit(self):
        index, ver = self.render(self.BASE + "GPU_DEVICE=one T4\n")
        self.assertEqual(self.note(index), "CUDA ran on Colab: one one T4, on the release commit itself.")
        self.assertIn("<dt>Commits</dt><dd>The release commit <code>bbc1a1eb</code> itself</dd>", ver)
        index, _ = self.render(self.BASE + "GPU_DEVICE=T4\nGPU_COMMIT=f683a085\n")
        self.assertEqual(self.note(index), "CUDA ran on Colab: one T4. The tested commit <code>f683a085</code> has "
                                           "the same device code as the release commit.")

    def test_proof_over_several_commits(self):  # REV181 M2
        text = "The FP64 cases ran at <code>de4a62d6</code> and the FP32 identity cases at <code>f683a085</code>"
        index, ver = self.render(self.BASE + f"GPU_DEVICE=T4\nGPU_COUNT=two\nGPU_COMMIT_TEXT='{text}'\n")
        self.assertEqual(self.note(index), f"CUDA ran on Colab: two T4. {text}.")
        self.assertNotIn("release commit itself", index)
        self.assertIn(f"<dt>Commits</dt><dd>{text}</dd>", ver)
        index, _ = self.render(self.BASE + f"GPU_DEVICE=\nGPU_COUNT=a T4 and an RTX PRO 6000\nGPU_COMMIT_TEXT={text}\n")
        self.assertEqual(self.note(index), f"CUDA ran on Colab: a T4 and an RTX PRO 6000. {text}.")


if __name__ == "__main__":
    unittest.main()
