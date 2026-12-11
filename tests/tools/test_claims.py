# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/claims.py's leg check: each case a claim of data/claims.tsv names (its CASES selectors and the case tags in
parentheses in its label) runs in each build the claim lists. The claims of data/claims.tsv pass; rows that named an
FP64-only case under S I (VX2, MYNNSF1/2, ADN3B/ADN3R before 1.8.2) fail; and every mutant that drops one named
case's leg in one listed build fails (no model binary, no data)."""

import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import claims  # noqa: E402

CASES = claims.load_cases()
TAGS = {k.tag for k in CASES if k.tag}


def read_claims(lines):
    """Claims parsed from claim lines (tab-separated, as in data/claims.tsv) of a one-row file."""
    with tempfile.NamedTemporaryFile("w", suffix=".tsv", delete=False, encoding="utf-8") as f:
        f.write("row\tr\tC\tverified\ttext\n")
        for line in lines:
            f.write("claim\tr\t" + line + "\n")
    try:
        return claims.read_tsv(f.name)[1]
    finally:
        os.unlink(f.name)


class LegCheck(unittest.TestCase):
    def test_tsv_passes(self):
        _, real = claims.read_tsv()
        self.assertEqual(claims.leg_failures(real, CASES), [])
        self.assertEqual(claims.failures(real, claims.evaluate(real, CASES)), [])

    def test_fp64_only_case_under_fp32_fails(self):
        old = ["vortex following (VX1, VX2)\tdomains.vortex_following=true\t-\tDGSI N:DGSI",
               "MYNN WRF defaults (MYNN, MYNNSF1, MYNNSF2)\t-\tmynn,mynnsf1,mynnsf2\tDGSI R:DG",
               "adaptive time step on a two-way nest (ADN3, ADN3B, ADN3R)\ttime.adaptive=true\tadn3,adn3b,adn3r\t"
               "DGSI R:DG N:DGSI RN:DG"]
        for line, tags in zip(old, (["vx2"], ["mynnsf1", "mynnsf2"], ["adn3b", "adn3r"])):
            c = read_claims([line])
            # the claim check alone passes them: one named case per build is enough for it
            self.assertEqual(claims.failures(c, claims.evaluate(c, CASES)), [], line)
            bad = claims.leg_failures(c, CASES)
            self.assertEqual(len(bad), len(tags), bad)
            for t, b in zip(tags, bad):
                self.assertIn(repr(t), b)
                self.assertIn("S I", b)

    def test_label_tags_are_named(self):
        c = read_claims(["x (VX1, VX2; WRF real\\*4)\t-\t-\tD"])[0]
        self.assertEqual(claims.named_cases(c, TAGS), ["vx1", "vx2"])
        c = read_claims(["MYNN (5) with RRTM LW (1)\t-\tmynn\tD"])[0]
        self.assertEqual(claims.named_cases(c, TAGS), ["mynn"])  # tags outside parentheses are words

    def test_unknown_named_case_fails(self):
        self.assertTrue(claims.leg_failures(read_claims(["x\t-\tzzselftest\tD"]), CASES))

    def test_mutants_drop_one_leg(self):
        """Every (claim, named case, listed build) of data/claims.tsv: without that case's suite legs in that build
        the check fails."""
        _, real = claims.read_tsv()
        n = 0
        for c in real:
            builds = sorted({b for _, bl in c["chk"] for b in bl})
            variants = [p for _, p in claims._variants(c["preds"])]
            for s in claims.named_cases(c, TAGS):
                for b in builds:
                    drop = {k.name for k in CASES if k.build == claims.BUILDS[b]
                            and any(claims._matches(k, p, [s]) for p in variants)}
                    self.assertTrue(drop, (c["where"], s, b))
                    mutant = [k for k in CASES if k.name not in drop]
                    self.assertTrue(claims.leg_failures([c], mutant), (c["where"], s, b, "mutant not caught"))
                    n += 1
        self.assertGreater(n, 50)


if __name__ == "__main__":
    unittest.main()
