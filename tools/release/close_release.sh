#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Release close-out of CPPWRF VERSION, run after CI and the GPU proof are verified and main and the tag vVERSION are
# pushed. It
#   (a) creates the GitHub release vVERSION from a body file (gh release create --verify-tag), after checking that the
#       tag points at SHA, that origin/main contains SHA and that CMakeLists.txt at SHA has VERSION;
#   (b) looks up the Zenodo DOI of vVERSION (Zenodo API; when Zenodo refuses, DataCite's record of the concept DOI;
#       a DOI found in the release body or the README at the tag is used only when DataCite confirms its version).
#       It never guesses a DOI: when none is confirmed the site keeps its DOI list and the checklist says so;
#   (c) updates the website repository on the branch release/vVERSION in a separate git worktree: release links and
#       version labels, the verification ledger from a numbers file, the version DOI and the BibLaTeX entry on the
#       cite page, then tools/sync_chrome.py. It commits on that branch and prints the diff; only --push
#       fast-forwards the site's main to it and pushes (the site goes live);
#   (d) lists the remote branches merged into origin/main and deletes them only with --delete-merged: never main or
#       HEAD, never a branch of KEEP_BRANCHES (the CI configuration branches tools/GITLABCI and tools/CIRCLECI, which
#       the CI submit scripts read), never a train/vXYZ whose release tag vX.Y.Z does not exist, never a branch with
#       commits main lacks;
#   (e) prints a checklist of what was done and what is left by hand.
#
#   tools/release/close_release.sh VERSION SHA [--dry-run] [--body FILE] [--numbers FILE] [--site DIR]
#                                  [--doi-wait MINUTES] [--push] [--delete-merged]
#                                  [--skip-release] [--skip-doi] [--skip-site] [--skip-branches]
#
# --dry-run changes nothing remote and nothing in the site repository: (a) prints the gh command, (b) looks the DOI
# up once, (c) edits a temporary worktree, prints the diff and removes it, (d) lists. git fetch still runs.
#
# Numbers file (KEY=VALUE lines, # comments; values may be quoted; HTML allowed in GPU_DEVICE):
#   CPU_JOBS=37/37                 CPU CI figure (the site's row counts jobs or cases)
#   CPU_DETAIL="1017 against WRF at tolerance 0, ..."   (optional) what the CPU figure holds, before the commit
#   CI_URL=https://github.com/Xassemblianist/cppwrf-data/actions/runs/N   (optional)
#   CI_TEXT="CI run N"             link text (default "CI run N" from CI_URL)
#   CI_COMMIT=7bea5773             commit the CPU CI ran on (default SHA)
#   CUDA_FP64=593/593              CUDA FP64 vs WRF real*8 checks
#   CUDA_FP64_SPLIT="569 cases and 24 restart checks"   (optional)
#   FP32_ID=151/151                CUDA FP32 identity vs WRF real*4 checks
#   FAST_FP32=47/47                fast CUDA FP32 checks (optional; left out or FAST_FP32=deprecated: the site's row
#                                  "Fast CUDA FP32 (deprecated)", without a figure, stays as it is)
#   GPU_HOST="Colab G4"
#   GPU_DEVICE='NVIDIA RTX PRO 6000 Blackwell, <code>sm_120</code>, <code>nvcc</code> 13.1.115'
#   GPU_COMMIT=a0b976b5            commit of the GPU proof (default SHA)
#   GPU_COMMIT_TEXT='...'          (optional) the verification page's Commit / Commits row as it is (a proof over
#                                  several runs), in place of the sentence made from GPU_COMMIT; the index page's
#                                  CUDA note ends with it too ("CUDA ran on <GPU_HOST>: <GPU_COUNT> <GPU_DEVICE>.
#                                  <GPU_COMMIT_TEXT>.")
#   GPU_COUNT=one                  (optional) how many of GPU_DEVICE ran ("one" by default; "two" for 2x T4, or a
#                                  phrase such as "a T4 and an RTX PRO 6000" with GPU_DEVICE='' for several devices)
# Without --numbers the ledger figures are left as they are and the checklist says so.
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
CONCEPT_DOI=10.5281/zenodo.24442751
# remote branches --delete-merged never deletes: the CI configuration branches (tools/ci/gitlab_submit.sh,
# tools/ci/circleci_submit.sh --config-branch)
KEEP_BRANCHES=(tools/GITLABCI tools/CIRCLECI)
GIT_ID=(-c user.name=Xassemblianist -c user.email=106768809+Xassemblianist@users.noreply.github.com)
usage() { sed -n '2,/^set -euo/p' "${BASH_SOURCE[0]}" | sed '$d; s/^# \{0,1\}//'; exit 2; }

VERSION=${1:-}; SHA_IN=${2:-}
[ -n "$VERSION" ] && [ -n "$SHA_IN" ] || usage
shift 2
DRY=0 BODY="" NUMBERS="" SITE=$HOME/sidework/cppwrf-site DOI_WAIT="" PUSH=0 DELETE=0
SKIP_REL=0 SKIP_DOI=0 SKIP_SITE=0 SKIP_BR=0
while [ $# -gt 0 ]; do
  case $1 in
    --dry-run) DRY=1 ;;
    --body) BODY=$(realpath "$2"); shift ;;
    --numbers) NUMBERS=$(realpath "$2"); shift ;;
    --site) SITE=$(realpath "$2"); shift ;;
    --doi-wait) DOI_WAIT=$2; shift ;;
    --push) PUSH=1 ;;
    --delete-merged) DELETE=1 ;;
    --skip-release) SKIP_REL=1 ;;
    --skip-doi) SKIP_DOI=1 ;;
    --skip-site) SKIP_SITE=1 ;;
    --skip-branches) SKIP_BR=1 ;;
    -h|--help) usage ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[[ $VERSION =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "VERSION must be X.Y.Z, not $VERSION" >&2; exit 2; }
[ -z "$DOI_WAIT" ] && { [ $DRY = 1 ] && DOI_WAIT=0 || DOI_WAIT=30; }
[[ $DOI_WAIT =~ ^[0-9]+$ ]] || { echo "--doi-wait takes whole minutes" >&2; exit 2; }
[ -z "$NUMBERS" ] || [ -f "$NUMBERS" ] || { echo "no numbers file $NUMBERS" >&2; exit 2; }
TAG=v$VERSION
CHECK=()   # checklist lines
done_() { CHECK+=("[x] $*"); }
todo_() { CHECK+=("[ ] $*"); }
info() { echo "== $*"; }
run() { if [ $DRY = 1 ]; then echo "   (dry-run) $*"; else "$@"; fi; }

origin_url=$(git -C "$REPO" remote get-url origin)
GH_REPO=$(sed -E 's#(git@github.com:|https://github.com/)##; s#\.git$##' <<< "$origin_url")
info "fetching origin of $GH_REPO"
git -C "$REPO" fetch -q --prune --tags origin
SHA=$(git -C "$REPO" rev-parse -q --verify "$SHA_IN^{commit}") || { echo "unknown commit $SHA_IN" >&2; exit 1; }
SHORT=${SHA:0:8}

# ---------------------------------------------------------------- (a) checks and the GitHub release
fail=0
tag_sha=$(git -C "$REPO" ls-remote origin "refs/tags/$TAG^{}" | cut -f1)
[ -n "$tag_sha" ] || tag_sha=$(git -C "$REPO" ls-remote origin "refs/tags/$TAG" | cut -f1)
if [ -z "$tag_sha" ]; then echo "tag $TAG is not on origin" >&2; fail=1
elif [ "$tag_sha" != "$SHA" ]; then echo "tag $TAG points at ${tag_sha:0:8}, not at $SHORT" >&2; fail=1
else done_ "tag $TAG on origin points at $SHORT"; fi
if git -C "$REPO" merge-base --is-ancestor "$SHA" origin/main; then
  [ "$(git -C "$REPO" rev-parse origin/main)" = "$SHA" ] && done_ "origin/main is $SHORT" ||
    done_ "origin/main contains $SHORT (main is $(git -C "$REPO" rev-parse --short=8 origin/main))"
else echo "origin/main does not contain $SHORT: push main first" >&2; fail=1; fi
cm=$(git -C "$REPO" show "$SHA:CMakeLists.txt" | sed -nE 's/^project\(CPPWRF VERSION ([0-9.]+).*/\1/p')
[ "$cm" = "$VERSION" ] || { echo "CMakeLists.txt at $SHORT has version $cm, not $VERSION" >&2; fail=1; }
[ $fail = 0 ] || exit 1

REL_DATE=""
if [ $SKIP_REL = 0 ]; then
  info "(a) GitHub release $TAG"
  if pub=$(gh release view "$TAG" -R "$GH_REPO" --json publishedAt -q .publishedAt 2>/dev/null); then
    REL_DATE=$(date -u -d "$pub" +%F)
    done_ "GitHub release $TAG already exists (published $REL_DATE): left as it is"
  else
    [ -n "$BODY" ] || { echo "the release does not exist: pass --body FILE" >&2; exit 1; }
    [ -s "$BODY" ] || { echo "empty body file $BODY" >&2; exit 1; }
    if grep -n -i -E 'TODO|TBD|XXX|PLACEHOLDER|\[[^]]*(run id|fill|tbd)[^]]*\]' "$BODY"; then
      echo "the body file has placeholders (lines above)" >&2; exit 1
    fi
    grep -q -F "$VERSION" "$BODY" || { echo "the body file never names $VERSION" >&2; exit 1; }
    run gh release create "$TAG" -R "$GH_REPO" --verify-tag --title "CPPWRF $VERSION" --notes-file "$BODY" --latest
    REL_DATE=$(date -u +%F)
    [ $DRY = 1 ] && todo_ "GitHub release $TAG (dry-run: not created)" ||
      done_ "GitHub release created: https://github.com/$GH_REPO/releases/tag/$TAG"
  fi
else
  REL_DATE=$(gh release view "$TAG" -R "$GH_REPO" --json publishedAt -q .publishedAt 2>/dev/null | xargs -r -I{} date -u -d {} +%F || true)
  todo_ "GitHub release skipped (--skip-release)"
fi
[ -n "$REL_DATE" ] || REL_DATE=$(date -u +%F)

# ---------------------------------------------------------------- (b) Zenodo DOI
DOI=""
if [ $SKIP_DOI = 0 ]; then
  info "(b) Zenodo DOI of $TAG (waiting up to $DOI_WAIT min)"
  cand=$({ gh release view "$TAG" -R "$GH_REPO" --json body -q .body 2>/dev/null || true
           git -C "$REPO" show "$SHA:README.md" 2>/dev/null || true; } |
         grep -o -E '10\.5281/zenodo\.[0-9]+' | grep -v -x -F "$CONCEPT_DOI" | sort -u | tr '\n' ' ' || true)
  deadline=$(( $(date +%s) + DOI_WAIT * 60 ))
  while :; do
    if out=$(python3 - "$VERSION" "$CONCEPT_DOI" "$GH_REPO" "$cand" <<'PY'
import json, sys, urllib.request
version, concept, repo, cand = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4].split()
tree = f"https://github.com/{repo}/tree/v{version}".lower()
UA = {"User-Agent": "cppwrf-release-tool", "Accept": "application/json"}

def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=30) as r:
        return json.load(r)

def ver_ok(v):
    return (v or "").lstrip("v") == version

notes = []
# 1. Zenodo: the concept record resolves to the latest version; its versions link lists them all
try:
    latest = get(f"https://zenodo.org/api/records/{concept.rsplit('.', 1)[1]}")
    hits, url = [], latest["links"]["versions"] + "?size=25&sort=-version"   # 25 = anonymous page limit
    while url and len(hits) < 500:
        page = get(url)
        hits += page["hits"]["hits"]
        url = page.get("links", {}).get("next")
    for h in hits:
        rel = [r.get("identifier", "").lower() for r in h["metadata"].get("related_identifiers", [])]
        if ver_ok(h["metadata"].get("version")) and tree in rel:
            print(f"{h['doi']} zenodo"); sys.exit(0)
    notes.append(f"zenodo: no record of v{version} among {len(hits)} versions")
except Exception as e:  # 403 from some networks, timeouts
    notes.append(f"zenodo: {e}")

# 2. DataCite: the concept DOI's HasVersion list, each version DOI checked for version, concept and tag
def datacite(doi):
    a = get(f"https://api.datacite.org/dois/{doi}")["data"]["attributes"]
    rel = {(r.get("relatedIdentifier", "").lower(), r.get("relationType")) for r in a.get("relatedIdentifiers", [])}
    return a, rel

def confirmed(doi):
    a, rel = datacite(doi)
    return ver_ok(a.get("version")) and (concept.lower(), "IsVersionOf") in rel and (tree, "IsSupplementTo") in rel

try:
    a, rel = datacite(concept)
    versions = sorted((d for d, t in rel if t == "HasVersion"), key=lambda d: int(d.rsplit(".", 1)[1]), reverse=True)
    for d in list(dict.fromkeys(cand + versions)):
        if confirmed(d):
            print(f"{d} datacite{' (from the release/README)' if d in cand else ''}"); sys.exit(0)
    notes.append(f"datacite: no version DOI of v{version} among {len(versions)} (+{len(cand)} from release/README)")
except Exception as e:
    notes.append(f"datacite: {e}")
    if cand:
        notes.append("unconfirmed DOIs in the release/README (not used): " + " ".join(cand))
print("; ".join(notes)); sys.exit(1)
PY
    ); then
      DOI=${out%% *}; src=${out#* }
      done_ "Zenodo DOI of $TAG: $DOI (confirmed by $src)"
      break
    fi
    echo "   $out"
    [ "$(date +%s)" -lt "$deadline" ] || break
    sleep 60
  done
  [ -n "$DOI" ] || todo_ "Zenodo DOI of $TAG not found yet: rerun with --skip-release --skip-branches later"
else
  todo_ "Zenodo DOI lookup skipped (--skip-doi)"
fi

# ---------------------------------------------------------------- (c) website
if [ $SKIP_SITE = 0 ]; then
  info "(c) website $SITE"
  [ -f "$SITE/tools/sync_chrome.py" ] || { echo "$SITE is not the website repository" >&2; exit 1; }
  git -C "$SITE" fetch -q origin
  SBR=release/$TAG
  if [ $DRY = 1 ]; then
    WT=$(mktemp -d "$HOME/cppwrf_scratch/site_dry.XXXXXX")
    git -C "$SITE" worktree add -q --detach "$WT" origin/main
  else
    WT=$(dirname "$SITE")/cppwrf-site-$TAG
    if [ -d "$WT" ]; then :
    elif git -C "$SITE" rev-parse -q --verify "refs/heads/$SBR" > /dev/null; then git -C "$SITE" worktree add -q "$WT" "$SBR"
    else git -C "$SITE" worktree add -q -b "$SBR" "$WT" origin/main; fi
  fi
  python3 - "$WT" "$VERSION" "$SHA" "$DOI" "$REL_DATE" "$NUMBERS" <<'PY'
import pathlib, re, sys
root, version, sha, doi, date, numbers = sys.argv[1:7]
root = pathlib.Path(root)
new = "v" + version
sync = root / "tools/sync_chrome.py"
old = re.search(r'^RELEASE = "(v[0-9.]+)"', sync.read_text(), re.M).group(1)
print(f"   site release {old} -> {new}")
o = re.escape(old)
# lines that name an earlier version on purpose: the cite page's DOI list and the per-version additions
keep = re.compile(r'<dt>v[0-9.]+</dt>|class="mono">v[0-9.]+</span> additions|^\s*<p>v[0-9.]+ adds ')

def edit(path, fn):
    t = path.read_text()
    n = fn(t)
    if n != t:
        path.write_text(n)

def bump(t):
    if old == new:
        return t
    return "".join(l if keep.search(l) else re.sub(o + r"(?![0-9])", new, l) for l in t.splitlines(True))

for p in sorted(root.glob("*.html")) + [root / "README.md", sync]:
    edit(p, bump)

def cite(t):
    t = re.sub(r"(version  = \{)[0-9.]+(\})", rf"\g<1>{version}\2", t)
    t = re.sub(r"(date     = \{)[0-9-]+(\})", rf"\g<1>{date}\2", t)
    if doi and f"<dt>{new}</dt>" not in t:
        t = re.sub(r"(\n(\s*)<dt>All versions</dt>.*\n)",
                   lambda m: m.group(1) + f'{m.group(2)}<dt>{new}</dt><dd><a href="https://doi.org/{doi}">{doi}</a></dd>\n',
                   t, count=1)
    return t
edit(root / "cite.html", cite)

if numbers:
    kv = {}
    for line in pathlib.Path(numbers).read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        k, _, v = line.partition("=")
        v = v.strip()
        if len(v) >= 2 and v[0] == v[-1] and v[0] in "'\"":
            v = v[1:-1]
        kv[k.strip()] = v
    need = ["CPU_JOBS", "CUDA_FP64", "FP32_ID", "GPU_HOST", "GPU_DEVICE"]
    miss = [k for k in need if not kv.get(k) and not (k == "GPU_DEVICE" and kv.get("GPU_COUNT"))]
    if miss:
        sys.exit("numbers file lacks " + ", ".join(miss))
    # the fast CUDA FP32 build: a figure, or deprecated (the site's row without a figure stays)
    fast = kv.get("FAST_FP32") or "deprecated"
    for k, v in (("CPU_JOBS", kv["CPU_JOBS"]), ("CUDA_FP64", kv["CUDA_FP64"]), ("FP32_ID", kv["FP32_ID"]),
                 ("FAST_FP32", fast)):
        if not re.fullmatch(r"\d+/\d+", v) and not (k == "FAST_FP32" and v == "deprecated"):
            sys.exit(f"{k}={v} is not N/M" + (" or deprecated" if k == "FAST_FP32" else ""))
    ci_commit = kv.get("CI_COMMIT", sha)[:8]
    gpu_commit = kv.get("GPU_COMMIT", sha)[:8]
    url = kv.get("CI_URL", "")
    text = kv.get("CI_TEXT") or (f"CI run {url.rstrip('/').rsplit('/', 1)[1]}" if url else "")
    if not text:
        sys.exit("numbers file needs CI_URL or CI_TEXT")
    ci_ref = f'<a href="{url}">{text}</a>' if url else text
    ci_ref_cap = f'<a href="{url}">{text[0].upper() + text[1:]}</a>' if url else text[0].upper() + text[1:] + "."
    split = kv.get("CUDA_FP64_SPLIT", "")
    detail = kv.get("CPU_DETAIL", "")
    same = sha.startswith(gpu_commit)

    def fig(t, dt, value, unit):
        pat = r"(<dt>" + re.escape(dt) + r"</dt>\s*<dd class=\"fig\">)\d+/\d+(<small>(?:" + unit + "))"
        t2, n = re.subn(pat, rf"\g<1>{value}\2", t)
        if n != 1:
            sys.exit(f"ledger row '{dt}' not found once")
        return t2

    def cond(t, dt, text):
        pat = r"(<dt>" + re.escape(dt) + r"</dt>\s*<dd class=\"fig\">.*?</dd>\s*<dd class=\"cond\">).*?(</dd>)"
        t2, n = re.subn(pat, lambda m: m.group(1) + text + m.group(2), t, flags=re.S)
        if n != 1:
            sys.exit(f"ledger condition of '{dt}' not found once")
        return t2

    def ledger(t, page):
        t = fig(t, "CPU CI, full suite", kv["CPU_JOBS"], "jobs|cases")
        t = fig(t, "CUDA FP64 vs WRF real*8", kv["CUDA_FP64"], "checks")
        t = fig(t, "CUDA FP32 identity vs WRF real*4", kv["FP32_ID"], "checks")
        if fast == "deprecated":
            if not re.search(r"<dt>Fast CUDA FP32 \(deprecated\)</dt>\s*<dd class=\"fig\">[^<]*<small>not run</small>", t):
                sys.exit("ledger row 'Fast CUDA FP32 (deprecated)' (no figure) not found: give FAST_FP32=N/M")
        else:
            t = fig(t, "Fast CUDA FP32 (opt-in)" if page == "index" else "Fast CUDA FP32", fast, "checks")
        if page == "index":
            t = cond(t, "CPU CI, full suite",
                     (f"{detail}. " if detail else "") +
                     f"{'Release commit' if ci_commit == sha[:8] else 'Commit'} <code>{ci_commit}</code>, {ci_ref}.")
            t = cond(t, "CUDA FP64 vs WRF real*8", f"{split}, tolerance 0." if split else "Tolerance 0.")
            where = ("on the release commit itself" if same else
                     f"The tested commit <code>{gpu_commit}</code> has the same device code as the release commit")
            dev = " ".join(x for x in (kv.get("GPU_COUNT") or "one", kv["GPU_DEVICE"]) if x)
            if kv.get("GPU_COMMIT_TEXT"):  # a proof over several runs / commits: its own sentence, here too
                note = f"CUDA ran on {kv['GPU_HOST']}: {dev}. {kv['GPU_COMMIT_TEXT'].rstrip('.')}."
            else:
                note = (f"CUDA ran on {kv['GPU_HOST']}: {dev}, {where}." if same else
                        f"CUDA ran on {kv['GPU_HOST']}: {dev}. {where}.")
            t, n = re.subn(r'(<p class="note after-ledger">)CUDA ran on .*?(?= <a href="verification\.html">)',
                           lambda m: m.group(1) + note, t, flags=re.S)
            if n != 1:
                sys.exit("index.html: CUDA note not found once")
        else:
            t = cond(t, "CPU CI, full suite",
                     f"The full suite passed on the {'release commit ' if ci_commit == sha[:8] else 'commit '}"
                     f"<code>{ci_commit}</code>" + (f": {detail}. " if detail else ". ") + ci_ref_cap)
            t = cond(t, "CUDA FP64 vs WRF real*8",
                     f"{split} passed at tolerance 0." if split else "Passed at tolerance 0.")
            commit = (f"The release commit <code>{sha[:8]}</code> itself" if same else
                      f"The tested commit <code>{gpu_commit}</code> has the same device code as the release commit "
                      f"<code>{sha[:8]}</code>")
            commit = kv.get("GPU_COMMIT_TEXT") or commit
            for dt, val in (("GPU", f"{kv['GPU_HOST']}: {kv['GPU_DEVICE']}"), ("Commits?", commit)):
                t, n = re.subn(r"(<dt>" + dt + r"</dt><dd>).*?(</dd>)", lambda m: m.group(1) + val + m.group(2), t)
                if n != 1:
                    sys.exit(f"verification.html: conditions row {dt} not found once")
        return t

    edit(root / "index.html", lambda t: ledger(t, "index"))
    edit(root / "verification.html", lambda t: ledger(t, "verification"))
    print("   ledger figures from " + numbers)
PY
  (cd "$WT" && python3 tools/sync_chrome.py > /dev/null)
  git -C "$WT" --no-pager diff --stat
  git -C "$WT" --no-pager diff --color=never
  changed=$(git -C "$WT" status --porcelain | wc -l)
  if [ $DRY = 1 ]; then
    git -C "$SITE" worktree remove --force "$WT"
    todo_ "website: $changed files would change (dry-run diff above, nothing kept)"
  elif [ "$changed" -gt 0 ]; then
    msg="$TAG"; [ -n "$DOI" ] && msg="$msg (Zenodo DOI $DOI)"
    git -C "$WT" add -A
    git "${GIT_ID[@]}" -C "$WT" commit -q -m "$msg"
    done_ "website: committed $(git -C "$WT" rev-parse --short HEAD) on $SBR in $WT"
  else
    done_ "website: $SBR already up to date ($(git -C "$WT" rev-parse --short HEAD))"
  fi
  if [ $DRY = 0 ]; then
    if [ $PUSH = 1 ]; then
      git -C "$WT" push -q origin "HEAD:refs/heads/main"   # fast-forward only: refuses if site main moved
      done_ "website: pushed $SBR to the site's main (GitHub Pages deploys it); check https://cppwrf.org"
    elif [ "$(git -C "$WT" rev-parse HEAD)" != "$(git -C "$SITE" rev-parse origin/main)" ]; then
      todo_ "website: review the diff, then rerun with --push --skip-release --skip-branches (or push $SBR to main)"
    fi
  fi
  [ -n "$NUMBERS" ] || todo_ "website: ledger figures unchanged (no --numbers)"
  todo_ "website by hand: verification.html '$TAG additions' paragraph and the limits list, if this release changes them"
  [ -n "$DOI" ] || todo_ "website: cite page has no $TAG DOI yet"
else
  todo_ "website skipped (--skip-site)"
fi

# ---------------------------------------------------------------- (d) merged remote branches
if [ $SKIP_BR = 0 ]; then
  info "(d) remote branches merged into origin/main"
  del=() keep=()
  while read -r ref; do
    b=${ref#origin/}
    case $b in HEAD|main) continue ;; esac
    if printf '%s\n' "${KEEP_BRANCHES[@]}" | grep -qxF -- "$b"; then keep+=("$b (CI configuration branch)"); continue; fi
    if [ -n "$(git -C "$REPO" rev-list -n1 "origin/main..$ref")" ]; then keep+=("$b (commits not in main)"); continue; fi
    if [[ $b =~ ^train/v([0-9])([0-9])([0-9])$ ]]; then
      t="v${BASH_REMATCH[1]}.${BASH_REMATCH[2]}.${BASH_REMATCH[3]}"
      git -C "$REPO" rev-parse -q --verify "refs/tags/$t" > /dev/null || { keep+=("$b (no tag $t: train not released)"); continue; }
    elif [[ $b == train/* ]]; then keep+=("$b (train name without a version)"); continue
    fi
    del+=("$b")
  done < <(git -C "$REPO" branch -r --merged origin/main --format='%(refname:short)' | grep '^origin/')
  for b in "${del[@]}"; do echo "   merged: $b"; done
  for b in "${keep[@]}"; do echo "   kept:   $b"; done
  if [ ${#del[@]} = 0 ]; then done_ "no merged remote branches to delete"
  elif [ $DELETE = 1 ]; then
    run git -C "$REPO" push -q origin --delete "${del[@]}"
    [ $DRY = 1 ] && todo_ "would delete ${#del[@]} merged remote branches (dry-run)" ||
      done_ "deleted ${#del[@]} merged remote branches: ${del[*]}"
  else
    todo_ "${#del[@]} merged remote branches listed above; delete with --delete-merged --skip-release --skip-site"
  fi
else
  todo_ "branch cleanup skipped (--skip-branches)"
fi

# ---------------------------------------------------------------- (e) checklist
todo_ "CPPWRF repository: README / CITATION.cff version DOI line, packaging/spack version(\"$VERSION\"), in the next docs commit"
echo
echo "Release close-out of $TAG at $SHORT$([ $DRY = 1 ] && echo ' (dry-run)'):"
printf '  %s\n' "${CHECK[@]}"
