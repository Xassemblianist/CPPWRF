# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/release_facts.py on a small repository copy: the spans and version lines rendered from the facts, and every
mutant of a document (a changed number, an unknown key, a stale version line) or of the facts (an unused key, a
non-string value, a release_date that is neither a date nor the placeholder) failing; --pending lists every
placeholder (release_date included, which only CITATION.cff shows). The checkout's own documents
are current (also ctest docs_facts_current)."""

import io
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import release_facts  # noqa: E402

FACTS = '''version = "2.0.1"
release_date = "[DATE PENDING]"
candidate = "abcdef12"
suite_checks = "[CI PENDING]"
'''
README = ("Version <!-- fact:version -->0.0.0<!-- /fact -->: CI at <!-- fact:candidate -->x<!-- /fact -->, "
          "<!-- fact:suite_checks -->1<!-- /fact --> checks.\n")


class Facts(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = self.tmp.name
        os.makedirs(os.path.join(self.root, "data"))
        os.makedirs(os.path.join(self.root, "python", "cppwrf"))
        self.write("data/release_facts.toml", FACTS)
        self.write("README.md", README)
        self.write("CMakeLists.txt", "project(CPPWRF VERSION 1.0.0 LANGUAGES C CXX)\n")
        self.write("python/cppwrf/_version.py", '__version__ = "1.0.0"\n')
        self.write("CITATION.cff", 'version: "1.0.0"\ndate-released: "2026-01-01"\n')

    def tearDown(self):
        self.tmp.cleanup()

    def write(self, rel, text):
        with open(os.path.join(self.root, rel), "w", encoding="utf-8") as f:
            f.write(text)

    def read(self, rel):
        with open(os.path.join(self.root, rel), encoding="utf-8") as f:
            return f.read()

    def run_tool(self, *args):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = release_facts.main(list(args) + ["--root", self.root])
        return rc, out.getvalue()

    def test_render_then_check(self):
        self.assertEqual(self.run_tool("--check")[0], 1)  # stale spans and version lines
        self.assertEqual(self.run_tool()[0], 0)
        self.assertEqual(self.run_tool("--check")[0], 0)
        self.assertIn("<!-- fact:version -->2.0.1<!-- /fact -->", self.read("README.md"))
        self.assertIn("<!-- fact:candidate -->abcdef12<!-- /fact -->", self.read("README.md"))
        self.assertIn("VERSION 2.0.1 LANGUAGES", self.read("CMakeLists.txt"))
        self.assertIn('__version__ = "2.0.1"', self.read("python/cppwrf/_version.py"))
        self.assertIn('version: "2.0.1"', self.read("CITATION.cff"))
        self.assertIn('date-released: "2026-01-01"', self.read("CITATION.cff"))  # placeholder date: kept

    def test_date_rendered_once_known(self):
        self.write("data/release_facts.toml", FACTS.replace("[DATE PENDING]", "2026-12-20"))
        self.run_tool()
        self.assertIn('date-released: "2026-12-20"', self.read("CITATION.cff"))

    def test_mutants_fail(self):
        self.run_tool()
        good = self.read("README.md")
        for mutant in (good.replace("abcdef12", "abcdef13"),  # a number edited by hand
                       good + "<!-- fact:nokey -->1<!-- /fact -->\n",  # a key the facts lack
                       good.replace("<!-- fact:suite_checks -->", "<!-- fact:suite_checks -->9")):
            self.write("README.md", mutant)
            self.assertEqual(self.run_tool("--check")[0], 1, mutant)
        self.write("README.md", good)
        self.write("CMakeLists.txt", "project(CPPWRF VERSION 2.0.0 LANGUAGES C CXX)\n")
        rc, out = self.run_tool("--check")
        self.assertEqual(rc, 1)
        self.assertIn("CMakeLists.txt", out)
        self.run_tool()
        self.write("data/release_facts.toml", FACTS + 'unused_key = "1"\n')  # a fact in no span
        rc, out = self.run_tool("--check")
        self.assertEqual(rc, 1)
        self.assertIn("unused_key", out)
        self.write("data/release_facts.toml", FACTS + "diff_tests = 58\n")  # not a string
        with self.assertRaises(SystemExit):
            self.run_tool("--check")

    def test_pending(self):
        self.run_tool()
        rc, out = self.run_tool("--pending")
        self.assertEqual(rc, 1)
        self.assertIn("pending: suite_checks = [CI PENDING] (README.md)", out)
        # in no span, but CITATION.cff's date-released would keep the last release's date
        self.assertIn("pending: release_date = [DATE PENDING] (CITATION.cff)", out)
        self.write("data/release_facts.toml", FACTS.replace("[CI PENDING]", "1,127"))
        self.run_tool()
        rc, out = self.run_tool("--pending")
        self.assertEqual(rc, 1, out)  # the date alone still blocks the tag
        self.assertEqual(out.splitlines(), ["pending: release_date = [DATE PENDING] (CITATION.cff)"])
        self.write("data/release_facts.toml", FACTS.replace("[CI PENDING]", "1,127").replace("[DATE PENDING]",
                                                                                            "2026-12-20"))
        self.run_tool()
        self.assertEqual(self.run_tool("--pending"), (0, ""))
        self.assertIn('date-released: "2026-12-20"', self.read("CITATION.cff"))
        # an error of the facts (a key in no span) is printed and fails --pending too
        self.write("data/release_facts.toml", FACTS.replace("[CI PENDING]", "1,127").replace("[DATE PENDING]",
                                                                                            "2026-12-20")
                   + 'unused_key = "1"\n')
        rc, out = self.run_tool("--pending")
        self.assertEqual(rc, 1)
        self.assertIn("unused_key", out)

    def test_malformed_date_refused(self):
        self.run_tool()
        for bad in ("2026-12-32", "2026-02-30", "2026-2-01", "12/12/2026", "2026-12-12 ", "TBD", "[DATE]",
                    "[DATE PENDING] 2026-12-12", "[PENDING]", "[CI PENDING]", "[DATE  PENDING]"):
            self.write("data/release_facts.toml", FACTS.replace("[DATE PENDING]", bad))
            for mode in ((), ("--check",), ("--pending",)):
                with self.subTest(date=bad, mode=mode), self.assertRaises(SystemExit) as cm:
                    self.run_tool(*mode)
                self.assertIn("release_date", str(cm.exception))
        self.assertIn('date-released: "2026-01-01"', self.read("CITATION.cff"))  # nothing written

    def test_checkout_current(self):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = release_facts.main(["--check"])
        self.assertEqual(rc, 0, out.getvalue())


if __name__ == "__main__":
    unittest.main()
