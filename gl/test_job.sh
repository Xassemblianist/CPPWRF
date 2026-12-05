#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# One test job of the child pipeline (gl/gen.py): the "test" job of CPPMPAS .github/workflows/cpu_suite.yml.
# The build job's artifacts (art/: src.tar.zst, build.tar.zst, image.tar.zst, plan/) come with the job. Inputs:
# "common" (CPU jobs) and the job's reference releases, each downloaded from its release by ci/data.sh of the commit
# under test (gl/bin/gh stands in for gh) and checked against ci/data.tsv's SHA-256; no cache (a GitHub run restores
# the small ones from the Actions cache, checked the same way). The image archive is checked against the SHA-256 the
# build job recorded when it built it (IMAGE_SHA256, a variable of the child pipeline, not a file of the artifact).
# ctest runs in the image (ci/in_container.sh: fixed /w paths, the runner's uid 1001 as on GitHub, not root) under
# the Intel libmvec preload (ci/run_tests.sh). Writes logs/$SHARD/ (the run's out/ and status.txt).
# Variables: SHARD TESTS KIND (cpu|gpu) REFS IMAGE_SHA256 TOOLS.
set -uo pipefail
P=$CI_PROJECT_DIR
L=$P/logs/$SHARD
mkdir -p "$L"
finish() { echo "$1" > "$L/status.txt"; exit "$1"; }
apk add -q --no-progress $TOOLS || finish 10
export PATH=$P/gl/bin:$PATH GITHUB_WORKSPACE=$P
BASE=$P/w
trap '[ -f "$L/status.txt" ] || echo 13 > "$L/status.txt"' EXIT
set -e
df -h "$P"
mkdir -p src && zstd -dc art/src.tar.zst | tar -xf - -C src && rm art/src.tar.zst
mkdir -p plan && cp -r art/plan/. plan/
items=$REFS
[ "$KIND" = gpu ] || items="common $items"
for i in $items; do
  t0=$SECONDS ok=
  for a in 1 2 3; do
    rm -rf "dl/$i"
    if bash src/ci/data.sh fetch "$i" "dl/$i" > "$L/fetch_$i.log" 2>&1; then ok=1; break; fi
    tail -5 "$L/fetch_$i.log"; echo "$i: download attempt $a failed"; sleep 20
  done
  [ -n "$ok" ] || { echo "$i: not downloaded from its release after 3 attempts"; finish 11; }
  echo "$i: downloaded from its release, checked ($(du -sh "dl/$i" | cut -f1), $((SECONDS - t0)) s)"
done
[[ $IMAGE_SHA256 =~ ^[0-9a-f]{64}$ ]] || { echo "no image SHA-256 from the build job"; finish 12; }
echo "$IMAGE_SHA256  art/image.tar.zst" | sha256sum --strict -c - || finish 12
for a in 1 2 3 4 5 6; do docker info > /dev/null 2>&1 && break; sleep 5; done
zstd -dc art/image.tar.zst | docker load && rm art/image.tar.zst
mkdir -p "$BASE" && zstd -dc art/build.tar.zst | tar -xf - -C "$BASE" && rm art/build.tar.zst
[ "$KIND" = gpu ] || bash src/ci/data.sh extract common dl/common "$BASE/data"
for r in $REFS; do bash src/ci/data.sh extract "$r" "dl/$r" "$BASE/data"; done
df -h "$P"
# the container runs as uid 1001 (in_container.sh: --user $(id -u):$(id -g)); what it writes must be its own
chown -R 1001:1001 "$P"
set +e
su-exec 1001:1001 bash src/ci/in_container.sh "$BASE" bash /w/ci/run_tests.sh "/w/plan/$TESTS" "$KIND"
st=$?
df -h "$P"; du -sh "$BASE"/* 2> /dev/null
cp -r "$BASE/out/." "$L/" 2> /dev/null
echo "test job $SHARD: exit status $st"
finish $st
