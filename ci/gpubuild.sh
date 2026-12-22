#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# gpubuild.sh: see .gitlab-ci.yml. Environment: KIND dp|id, REF, BASE, ARCH, CI_PROJECT_DIR.
set -euo pipefail
H=$CI_PROJECT_DIR; OUT=$H/out; mkdir -p "$OUT"
TOP=/home/cppwrf/gpu186/$KIND; C=/opt/cuda-13.1
export DEBIAN_FRONTEND=noninteractive
apt-get -qq update
apt-get -qq install -y --no-install-recommends ca-certificates curl git cmake make gcc g++ gfortran binutils pkg-config \
  libnetcdf-dev libnetcdff-dev python3 python3-numpy python3-netcdf4 zstd xz-utils > "$OUT/apt.log" 2>&1
U=https://developer.download.nvidia.com/compute/cuda/redist; mkdir -p $C /tmp/dl; cd /tmp/dl
curl -fsSL --retry 5 -o r.json $U/redistrib_13.1.1.json; sha256sum r.json
for c in cuda_nvcc cuda_cccl cuda_crt cuda_cudart libnvvm cuda_cuobjdump cuda_nvdisasm cuda_cuxxfilt cuda_nvtx \
    cuda_profiler_api cuda_culibos cuda_nvml_dev cuda_nvrtc libnvptxcompiler libnvjitlink libnvfatbin; do
  read -r rp s < <(python3 -c "import json;d=json.load(open('r.json'))['$c']['linux-x86_64'];print(d['relative_path'],d['sha256'])")
  f=$(basename "$rp"); curl -fsSL --retry 5 -o "$f" "$U/$rp"; echo "$s  $f" | sha256sum -c --status || { echo "bad digest $f"; exit 1; }
  tar xf "$f"; cp -a "${f%.tar.xz}/." $C/; rm -rf "${f%.tar.xz}" "$f"
done
ln -sfn lib $C/lib64  # nvcc looks in lib64, the redist packages use lib
export PATH=$C/bin:$PATH LIBRARY_PATH=$C/lib
$C/bin/nvcc --version | grep -q 'V13\.1\.115'; $C/bin/ptxas --version | grep -q 'V13\.1\.115'
[ "$KIND" = dp ] && { DP=ON; ID=OFF; } || { DP=OFF; ID=ON; }
build() {  # SHA DIR TARGET LOGNAME
  git init -q "$2/src"; git -C "$2/src" fetch -q --depth 1 https://github.com/Xassemblianist/CPPWRF "$1"
  git -C "$2/src" checkout -q --detach FETCH_HEAD; [ "$(git -C "$2/src" rev-parse HEAD)" = "$1" ]
  local t=$SECONDS
  cmake -S "$2/src" -B "$2/b" -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=$DP \
    -DCPPWRF_CUDA_FP32_IDENTITY=$ID -DCMAKE_CUDA_ARCHITECTURES="$ARCH" -DCMAKE_CUDA_COMPILER=$C/bin/nvcc > "$OUT/$4.cmake.log" 2>&1
  cmake --build "$2/b" -j"$(nproc)" --target "$3" > "$OUT/$4.build.log" 2>&1 || { grep -n -i 'error' "$OUT/$4.build.log" | head; exit 1; }
  echo "$4 $1 $KIND arch $ARCH built in $((SECONDS - t)) s"
}
build "$REF" "$TOP" all release
{ echo "kind=$KIND"; echo "commit=$REF"; echo "arch=$ARCH"; echo "double=$DP"; echo "identity=$ID"
  echo "nvcc=$($C/bin/nvcc --version | sed -n 's/.*release .*, V//p')"; g++ --version | head -1; ldd --version | head -1
  echo "cmake: $(sed -n 's/.*CPPWRF commit: /commit /p' "$OUT/release.cmake.log")"
  "$TOP/b/cppwrf" --version || echo "cppwrf --version rc=$?"; ldd "$TOP/b/cppwrf"; } | tee "$OUT/build_info.txt"
if grep -E 'not found|libcudart|/opt/cuda' "$OUT/build_info.txt"; then echo "a library of the build host is needed"; exit 1; fi
cp "$OUT/build_info.txt" "$TOP/build_info.txt"
( cd "$TOP/b" && ctest -N ) > "$OUT/ctest_list.txt"
# the bundle: everything of the build tree except objects, archives of objects and CMake's work files
cd /home/cppwrf/gpu186
find "$KIND/b" -name '*.o' -delete; find "$KIND/b" -name '*.a' -delete
( cd "$KIND" && find b -maxdepth 4 -type f -perm -u+x -not -path '*/CMakeFiles/*' -print0 | sort -z | xargs -0 sha256sum ) > "$OUT/binaries.sha256"
cp "$OUT/binaries.sha256" "$KIND/"
du -sh "$KIND/src" "$KIND/b"
tar cf - --owner=0 --group=0 "$KIND" | zstd -T0 -12 --long=30 -o "$OUT/cuda_$KIND.tar.zst"
( cd "$OUT" && sha256sum "cuda_$KIND.tar.zst" > "cuda_$KIND.tar.zst.sha256" ); ls -l "$OUT"
if [ "$(stat -c %s "$OUT/cuda_$KIND.tar.zst")" -gt 900000000 ]; then  # a job's artifacts may hold 1 GB: the package registry then
  curl -fsS --retry 3 -H "JOB-TOKEN: $CI_JOB_TOKEN" --upload-file "$OUT/cuda_$KIND.tar.zst" \
    "$CI_API_V4_URL/projects/$CI_PROJECT_ID/packages/generic/cuda/$REF/cuda_$KIND.tar.zst"
  rm "$OUT/cuda_$KIND.tar.zst"; echo "packages/generic/cuda/$REF/cuda_$KIND.tar.zst" > "$OUT/cuda_$KIND.in_registry"
fi
# machine code: min/max with a zero operand, then the kernels that differ from BASE's
dis() { $C/bin/cuobjdump -sass "$1" > "$2" 2>/dev/null; }
dis "$TOP/b/cppwrf" /tmp/new.sass
python3 "$H/ci/mmcount.py" /tmp/new.sass > "$OUT/minmax.txt"; head -1 "$OUT/minmax.txt"; grep zero "$OUT/minmax.txt" || echo "no zero-operand min/max"
if [ -n "$BASE" ]; then
  B=/home/cppwrf/base/$KIND; mkdir -p "$B"; build "$BASE" "$B" cppwrf base
  dis "$B/b/cppwrf" /tmp/old.sass
  python3 "$H/ci/sassdiff.py" /tmp/old.sass /tmp/new.sass "$C/bin/cu++filt" > "$OUT/sassdiff.txt"; head -40 "$OUT/sassdiff.txt" | cut -c1-300
fi
