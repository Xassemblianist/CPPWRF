# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/ci/cla_check.js (the decision logic of .github/workflows/cla.yml) through node: the sign phrase, the
allowlist (Xassemblianist, *[bot]), who must sign (the author, commit authors and committers, commits without a GitHub
account), the signature record and the verdict; mutants of the module (allowlist ignored, phrase loosened, record not
consulted, unlinked commits ignored) each fail a case. The workflow itself: no checkout, no run: step, actions pinned
by full commit SHA, permissions none at the top. Exit 77 (skip) without node."""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MODULE = os.path.join(ROOT, "tools", "ci", "cla_check.js")
WORKFLOW = os.path.join(ROOT, ".github", "workflows", "cla.yml")
NODE = shutil.which("node") or shutil.which("nodejs")
PHRASE = "I have read the CLA Document and I hereby sign the CLA"

# each case: the call (JavaScript expression on `m`) and its expected JSON value
CASES = [
    ("m.isSignComment(P)", True),
    ("m.isSignComment('  ' + P + '.\\n')", True),
    ("m.isSignComment(P + ' please')", False),
    ("m.isSignComment('I have read the CLA document and I hereby sign the CLA')", False),
    ("m.isSignComment('quote: ' + P)", False),
    ("m.isSignComment('Hello,\\r\\n' + P + '\\nThanks')", True),
    ("m.isSignComment('> ' + P + '\\nok')", False),
    ("m.isSignComment(null)", False),
    ("m.isAllowlisted('Xassemblianist')", True),
    ("m.isAllowlisted('xassemblianist')", True),
    ("m.isAllowlisted('dependabot[bot]')", True),
    ("m.isAllowlisted('github-actions[bot]')", True),
    ("m.isAllowlisted('mallory')", False),
    ("m.isAllowlisted('mallory[bot]x')", False),
    ("m.isAllowlisted('Xassemblianist2')", False),
    ("m.isAllowlisted('')", False),
    ("m.requiredSigners({login: 'alice', id: 1}, [{author: {login: 'bob', id: 2}, committer: {login: 'web-flow'}, "
     "commit: {author: {name: 'Bob'}}}, {author: null, commit: {author: {name: 'Carol'}}}, "
     "{author: {login: 'Alice', id: 1}, committer: {login: 'dave', id: 4}, commit: {author: {name: 'A'}}}])",
     {"signers": [{"login": "alice", "id": 1}, {"login": "bob", "id": 2}, {"login": "dave", "id": 4}],
      "unlinked": ["Carol"]}),
    ("m.decide([{login: 'alice', id: 1}], [], m.emptyRecord()).state", "failure"),
    ("m.decide([{login: 'alice', id: 1}], [], m.emptyRecord()).missing", ["alice"]),
    ("m.decide([{login: 'Xassemblianist', id: 9}, {login: 'renovate[bot]', id: 8}], [], m.emptyRecord()).state",
     "success"),
    ("m.decide([{login: 'alice', id: 1}], [], m.addSignature(m.emptyRecord(), {login: 'alice', id: 1, "
     "pullRequestNo: 5, repository: 'o/r', commentId: 7, createdAt: 't'})).state", "success"),
    ("m.decide([{login: 'alice', id: 1}], [], {signedContributors: [{name: 'ALICE', id: 99}]}).state", "success"),
    ("m.decide([{login: 'alice', id: 1}], [], {signedContributors: [{name: 'bob', id: 1}]}).state", "success"),
    ("m.decide([{login: 'alice', id: 1}, {login: 'bob', id: 2}], [], {signedContributors: [{name: 'alice', id: 1}]})"
     ".missing", ["bob"]),
    ("m.decide([{login: 'alice', id: 1}], ['Carol'], {signedContributors: [{name: 'alice', id: 1}]}).state",
     "failure"),
    ("m.decide([{login: 'x'.repeat(200), id: 1}], [], m.emptyRecord()).description.length <= 140", True),
    ("(() => { const r = m.addSignature(m.emptyRecord(), {login: 'a', id: 1}); "
     "return m.addSignature(r, {login: 'A', id: 1}) === r && r.signedContributors.length === 1; })()", True),
    ("m.addSignature(m.emptyRecord(), {login: 'alice', id: 1, pullRequestNo: 5, repository: 'o/r', commentId: 7, "
     "createdAt: '2026-12-12T00:00:00Z'})",
     {"signedContributors": [{"name": "alice", "id": 1, "pullRequestNo": 5, "repository": "o/r", "comment_id": 7,
                              "created_at": "2026-12-12T00:00:00Z"}]}),
    ("m.commentBody(m.decide([{login: 'alice', id: 1}], [], m.emptyRecord()), 'U').includes(P)", True),
    ("m.commentBody(m.decide([{login: 'alice', id: 1}], [], m.emptyRecord()), 'U').startsWith(m.MARKER)", True),
    ("m.commentBody(m.decide([], [], m.emptyRecord()), 'U').includes(P)", False),
]

# (name, replacement applied to the module source) -> some case must fail
MUTANTS = [
    ("allowlist ignored", ("return allowlist.some(", "return false && allowlist.some(")),
    ("phrase loosened", ("return t === PHRASE;", "return t.includes(PHRASE);")),
    ("case-insensitive phrase", ("return t === PHRASE;", "return t.toLowerCase() === PHRASE.toLowerCase();")),
    ("whole body only", ("return body.split(/\\r?\\n/).some(", "return [body].some(")),
    ("record not consulted", ("!isAllowlisted(u.login, allowlist) && !hasSigned(record || emptyRecord(), u)",
                              "!isAllowlisted(u.login, allowlist)")),
    ("unlinked ignored", ("const bad = unlinked || [];", "const bad = [];")),
    ("committers ignored", ("add(c.committer);", "void 0;")),
    ("wildcard as prefix only", ("if (!l.startsWith(parts[0]) || !l.endsWith(parts[parts.length - 1])) return false;",
                                 "if (!l.startsWith(parts[0])) return false;")),
]


def run_cases(module_path):
    """[(expression, value)] from node for every case of CASES on the module at module_path"""
    script = ("const m = require(%s); const P = m.PHRASE; const out = [];\n" % json.dumps(module_path) +
              "".join("out.push((() => { try { return %s; } catch (e) { return 'ERROR ' + e.message; } })());\n" % e
                      for e, _ in CASES) + "console.log(JSON.stringify(out));\n")
    r = subprocess.run([NODE, "-e", script], capture_output=True, text=True, timeout=60)
    if r.returncode:
        raise RuntimeError(r.stderr)
    return json.loads(r.stdout)


@unittest.skipIf(NODE is None, "node is not installed")
class Logic(unittest.TestCase):
    def test_cases(self):
        got = run_cases(MODULE)
        for (expr, want), value in zip(CASES, got):
            self.assertEqual(value, want, expr)

    def test_phrase_is_cla_md(self):
        with open(os.path.join(ROOT, "CLA.md"), encoding="utf-8") as f:
            self.assertIn(PHRASE, f.read())
        self.assertEqual(run_cases(MODULE)[0], True)

    def test_mutants_fail(self):
        with open(MODULE, encoding="utf-8") as f:
            src = f.read()
        with tempfile.TemporaryDirectory() as d:
            for name, (old, new) in MUTANTS:
                self.assertIn(old, src, name)
                path = os.path.join(d, name.replace(" ", "_") + ".js")
                with open(path, "w", encoding="utf-8") as f:
                    f.write(src.replace(old, new, 1))
                got = run_cases(path)
                failed = [e for (e, want), v in zip(CASES, got) if v != want]
                self.assertTrue(failed, f"mutant '{name}' passes every case")


class Workflow(unittest.TestCase):
    def test_hardening(self):
        with open(WORKFLOW, encoding="utf-8") as f:
            text = f.read()
        body = "\n".join(l for l in text.splitlines() if not l.lstrip().startswith("#"))
        self.assertNotIn("actions/checkout", body)
        self.assertIsNone(re.search(r"^\s*(-\s*)?run:", body, re.M), "a run: step")
        self.assertRegex(body, r"(?m)^permissions: \{\}$")
        uses = re.findall(r"(?m)^\s*(?:-\s*)?uses:\s*(\S+)", body)
        self.assertTrue(uses)
        for u in uses:
            self.assertRegex(u, r"^actions/github-script@[0-9a-f]{40}$", u)
        self.assertIn("pull_request_target", body)
        self.assertIn("issue_comment", body)
        self.assertIn("ref: context.sha", body)  # the logic from the workflow's own commit
        self.assertNotIn("github.event.comment.body }}", body)  # no untrusted text in an expression
        self.assertNotIn("head.ref", body)


if __name__ == "__main__":
    if NODE is None:
        print("skip: node is not installed")
        res = unittest.main(argv=[sys.argv[0], "Workflow"], exit=False).result
        sys.exit(77 if res.wasSuccessful() else 1)
    unittest.main()
