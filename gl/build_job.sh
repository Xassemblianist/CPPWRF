#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The build job (.gitlab-ci.yml): the "build" job of CPPMPAS .github/workflows/cpu_suite.yml.
# - the commit under test from github.com/Xassemblianist/CPPMPAS, or, for a commit that is not on GitHub, from the git
#   bundle in Xassemblianist/cppmpas-data's `jobs` release (gl/fetch_bundle.sh: a copy of CPPMPAS ci/fetch_bundle.sh,
#   kept here because it runs before the commit is checked out; the bundle's SHA-256 is checked);
# - the image of that commit (its ci/Dockerfile, built here with docker in the dind service: the pinned Debian 13
#   digest and APT snapshot), saved as art/image.tar.zst; its SHA-256 goes to the child pipeline as a variable;
# - the Release CPU build and the Intel libmvec preload (ci/build.sh in the image through ci/in_container.sh, as uid
#   1001 like the GitHub runner's user), Xassemblianist/cppmpas-data ci/mvec_intel at MVEC_COMMIT;
# - the plan (ci/plan.py of the commit) and the child pipeline (gl/gen.py).
# Variables: REF BUNDLE BUNDLE_SHA256 LABELS CASES MAX_PARALLEL RUNNER RUN_TAG MVEC_REPO MVEC_COMMIT TOOLS.
set -euo pipefail
P=$CI_PROJECT_DIR
cd "$P"
apk add -q --no-progress $TOOLS
export PATH=$P/gl/bin:$PATH GITHUB_WORKSPACE=$P
mkdir -p art logs/build
[[ $REF =~ ^[0-9a-f]{40}$ ]] || { echo "build: ref must be a full commit sha, not '$REF'"; exit 2; }
case $LABELS in all|short|long) ;; *) echo "build: labels must be all, short or long"; exit 2 ;; esac
git clone -q https://github.com/Xassemblianist/CPPMPAS src
if [ -n "$BUNDLE" ]; then
  bash gl/fetch_bundle.sh src "$BUNDLE" "$BUNDLE_SHA256" "$REF"
else
  git -C src checkout -q --detach "$REF"
fi
commit=$(git -C src rev-parse HEAD)
[ "$commit" = "$REF" ] || { echo "src is $commit, not $REF"; exit 1; }
mkdir -p plan && git -C src log -1 --format='%H %s' | tee plan/commit.txt
git clone -q --filter=blob:none --no-checkout "https://github.com/$MVEC_REPO" mvec-repo
git -C mvec-repo sparse-checkout set --no-cone ci/mvec_intel
git -C mvec-repo checkout -q --detach "$MVEC_COMMIT"
for a in 1 2 3 4 5 6; do docker info > /dev/null 2>&1 && break; sleep 5; done
docker version --format 'docker {{.Server.Version}}'
docker build --progress=plain -t cppmpas-ci src/ci > logs/build/docker_build.log 2>&1 ||
  { tail -60 logs/build/docker_build.log; exit 3; }
tail -3 logs/build/docker_build.log
docker save cppmpas-ci | zstd -T0 -6 -q -o art/image.tar.zst
IMAGE_SHA256=$(sha256sum art/image.tar.zst | cut -d' ' -f1)
docker run --rm cppmpas-ci cat /opt/packages.tsv > packages.tsv
ls -l art/image.tar.zst; echo "image archive sha256 $IMAGE_SHA256"
chown -R 1001:1001 "$P"
set +e
su-exec 1001:1001 bash src/ci/in_container.sh "$P/w" bash /w/ci/build.sh build
st=$?
cp w/out/*.log w/out/*.txt logs/build/ 2> /dev/null
[ $st = 0 ] || { echo "build: exit status $st"; exit $st; }
set -e
python3 src/ci/plan.py w/out/tests.json "$LABELS" plan --src-root src ${CASES:+--cases "$CASES"}
cp w/out/tests.json w/out/versions.txt packages.tsv plan/
tar -C w --exclude='*.o' --exclude='*.a' -cf - build | zstd -T0 -q -o art/build.tar.zst
tar -C src --exclude=.git -cf - . | zstd -T0 -q -o art/src.tar.zst
cp -r plan art/plan
ls -l art
COMMIT=$commit IMAGE_SHA256=$IMAGE_SHA256 BUILD_JOB_ID=$CI_JOB_ID PARENT_PIPELINE_ID=$CI_PIPELINE_ID TAG=$RUN_TAG \
  python3 gl/gen.py plan child.yml
