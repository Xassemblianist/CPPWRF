// SPDX-License-Identifier: GPL-3.0-or-later
// The decision logic of the CLA check (.github/workflows/cla.yml): pure functions, no network. The workflow reads this
// file from the repository at the workflow's own commit (the base branch for pull_request_target, the default branch
// for issue_comment: never the pull request's code) through the contents API and runs it inside actions/github-script.
// Tests: tests/tools/test_cla_check.py (ctest cla_check, through node when it is installed).
"use strict";

const PHRASE = "I have read the CLA Document and I hereby sign the CLA";
const ALLOWLIST = ["Xassemblianist", "*[bot]"];
const MARKER = "<!-- cppwrf-cla-check -->";

// login matches one allowlist entry: an exact login, or a pattern with '*' for any characters (case-insensitive, as
// GitHub logins are)
function isAllowlisted(login, allowlist = ALLOWLIST) {
  if (typeof login !== "string" || login === "") return false;
  const l = login.toLowerCase();
  return allowlist.some((p) => {
    const parts = p.toLowerCase().split("*");
    if (parts.length === 1) return l === parts[0];
    if (!l.startsWith(parts[0]) || !l.endsWith(parts[parts.length - 1])) return false;
    let pos = parts[0].length;
    const end = l.length - parts[parts.length - 1].length;
    if (pos > end) return false;
    for (const mid of parts.slice(1, -1)) {
      const i = l.indexOf(mid, pos);
      if (i < 0 || i + mid.length > end) return false;
      pos = i + mid.length;
    }
    return true;
  });
}

// a comment signs when one of its lines, without surrounding white space and one final period, is the phrase (CLA.md
// section 6: a comment containing the exact text); a quoted line ("> ...", a reply quoting another comment) does not
function isSignComment(body) {
  if (typeof body !== "string") return false;
  return body.split(/\r?\n/).some((line) => {
    let t = line.trim();
    if (t.endsWith(".")) t = t.slice(0, -1).trimEnd();
    return t === PHRASE;
  });
}

// who must sign: the pull request's author and the GitHub account of every commit author and committer (GitHub's
// web-flow committer excluded); commits whose author has no GitHub account are listed in `unlinked` (they cannot sign)
// prAuthor: {login, id}; commits: the pulls.listCommits items ({author: {login, id} | null, commit: {author: {name}}})
function requiredSigners(prAuthor, commits) {
  const byLogin = new Map();
  const unlinked = [];
  const add = (u) => {
    if (u && typeof u.login === "string" && u.login !== "" && !byLogin.has(u.login.toLowerCase()))
      byLogin.set(u.login.toLowerCase(), { login: u.login, id: u.id });
  };
  add(prAuthor);
  for (const c of commits || []) {
    if (c.author && c.author.login) add(c.author);
    else {
      const name = (c.commit && c.commit.author && c.commit.author.name) || "unknown";
      if (!unlinked.includes(name)) unlinked.push(name);
    }
    if (c.committer && c.committer.login && c.committer.login !== "web-flow") add(c.committer);
  }
  return { signers: [...byLogin.values()], unlinked };
}

// the signature record: {signedContributors: [{name, id, pullRequestNo, repository, comment_id, created_at}]}
function emptyRecord() {
  return { signedContributors: [] };
}

function hasSigned(record, user) {
  return (record.signedContributors || []).some(
    (s) => (user.id != null && s.id === user.id) || (typeof s.name === "string" && s.name.toLowerCase() === user.login.toLowerCase()));
}

// the record with this signature added (unchanged, same object, when the user has signed already)
function addSignature(record, sig) {
  const r = record && Array.isArray(record.signedContributors) ? record : emptyRecord();
  if (hasSigned(r, { login: sig.login, id: sig.id })) return r;
  return {
    ...r,
    signedContributors: [...r.signedContributors, {
      name: sig.login, id: sig.id, pullRequestNo: sig.pullRequestNo, repository: sig.repository,
      comment_id: sig.commentId, created_at: sig.createdAt,
    }],
  };
}

// the commit status of the pull request: {state: "success" | "failure", description, missing: [logins], unlinked}
function decide(signers, unlinked, record, allowlist = ALLOWLIST) {
  const missing = signers.filter((u) => !isAllowlisted(u.login, allowlist) && !hasSigned(record || emptyRecord(), u))
    .map((u) => u.login);
  const bad = unlinked || [];
  if (missing.length === 0 && bad.length === 0)
    return { state: "success", description: "All contributors have signed the CLA", missing, unlinked: bad };
  const parts = [];
  if (missing.length) parts.push(`not signed: ${missing.join(", ")}`);
  if (bad.length) parts.push(`commit authors without a GitHub account: ${bad.join(", ")}`);
  let description = `CLA ${parts.join("; ")}`;
  if (description.length > 140) description = description.slice(0, 137) + "...";  // the API's limit
  return { state: "failure", description, missing, unlinked: bad };
}

// the bot comment of a pull request (the workflow posts it when the check fails and updates it once it passes)
function commentBody(decision, claUrl) {
  if (decision.state === "success")
    return `${MARKER}\nAll contributors of this pull request have signed the [CLA](${claUrl}). Thank you.`;
  const lines = [MARKER, `Thank you for the pull request. Before it can be merged, each contributor needs to accept ` +
    `the [Contributor License Agreement](${claUrl}).`];
  if (decision.missing.length) {
    lines.push("", `To sign, ${decision.missing.map((l) => "@" + l).join(", ")}: post a comment on this pull request ` +
      "that contains the line:", "", "```text", PHRASE, "```");
  }
  if (decision.unlinked.length) {
    lines.push("", `Commits by ${decision.unlinked.join(", ")} are not linked to a GitHub account: add the commit ` +
      "e-mail address to the GitHub account (then push again), or rewrite the commits with a linked address.");
  }
  return lines.join("\n");
}

module.exports = {
  PHRASE, ALLOWLIST, MARKER, isAllowlisted, isSignComment, requiredSigners, emptyRecord, hasSigned, addSignature,
  decide, commentBody,
};
