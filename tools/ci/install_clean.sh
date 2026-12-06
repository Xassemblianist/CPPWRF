#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The documented install routes on a clean machine (.github/workflows/install_clean.yml): run as root in a pristine
# container, each step is a command of docs/INSTALL.md or docs/QUICKSTART.md, copied verbatim. doc() refuses a command
# that is not in the named document, so the docs cannot drift from what this script ran.
#   tools/ci/install_clean.sh STEP...    (from the source checkout whose docs are tested; results in $OUT)
# Steps, in the order given:
#   source      INSTALL.md 2-5: packages, git clone of the public repository at $INSTALL_SHA, CPU FP64 and FP32
#               builds, unit tests, cmake --install, the installed layout and both self-tests
#   pip         INSTALL.md 4: the cppwrf package into a virtual environment
#   tarball     INSTALL.md 6: cmake --build build-cpu --target package (after source); the tarball goes to $OUT
#   tarball-run INSTALL.md 6: the tarball of $OUT unpacked on a machine without a compiler and self-tested
#   quickstart  QUICKSTART.md: packages, WPS from packaging/docker/build-wps.sh, the UCAR static data, the
#               one-command forecast (MODE=cpu-fp32) and the map (after source)
#   verify      VERIFY.md: tools/verify/verify_my_machine.sh --quick in the clone (after source)
#   spack       INSTALL.md 7: Spack $SPACK_VERSION, the recipe at $INSTALL_SHA, CPU FP64 build and self-test; the
#               CUDA form resolved only
#   cuda        INSTALL.md 2-4: the GPU FP64 and FP32 builds for $CUDA_ARCH (compile and install; no GPU)
# Environment: INSTALL_SHA (default: this checkout's HEAD; must be on GitHub), OUT (default ./install_out),
# SPACK_VERSION (default v1.2.2), CUDA_ARCH (default 75).
set -euo pipefail
SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
DOCS=$SRC/docs
SHA=${INSTALL_SHA:-$(git -C "$SRC" rev-parse HEAD)}
OUT=$(mkdir -p "${OUT:-$SRC/install_out}" && cd "${OUT:-$SRC/install_out}" && pwd)
export DEBIAN_FRONTEND=noninteractive
# The docs' apt lines are interactive; a container has no terminal to answer "Do you want to continue?".
echo 'APT::Get::Assume-Yes "true";' > /etc/apt/apt.conf.d/90install-clean
command -v sudo > /dev/null || sudo() { "$@"; }
os=$(. /etc/os-release && echo "$ID$VERSION_ID")
CC14=()   # INSTALL.md 2: on Ubuntu 24.04, GCC 14 is selected at first configuration
[ "$os" = ubuntu24.04 ] && CC14=(-DCMAKE_C_COMPILER=gcc-14 -DCMAKE_CXX_COMPILER=g++-14)

step() { printf '\n===== %s (%s)\n' "$*" "$(date -u +%H:%M:%S)"; }
doc() {  # FILE COMMAND [ARG...]: COMMAND must appear verbatim in docs/FILE; it runs with the ARGs appended
  local f=$1 c=$2; shift 2
  grep -qF -- "$c" "$DOCS/$f" || { echo "install_clean: not in docs/$f: $c" >&2; exit 3; }
  echo "+ $c${*:+ $*}"
  eval "$c${*:+ $*}"
}
clone() {  # the public repository at $SHA in ~/CPPWRF
  cd ~
  [ -d CPPWRF ] || doc INSTALL.md 'git clone https://github.com/Xassemblianist/CPPWRF.git && cd CPPWRF'
  cd ~/CPPWRF
  git -c advice.detachedHead=false checkout -q "$SHA"
  git log -1 --format='source: %H %s' | cut -c1-120
}

for s in "$@"; do
  case $s in
    source)
      step "packages ($os)"
      doc INSTALL.md 'sudo apt update' > "$OUT/apt-update.log"
      doc INSTALL.md 'sudo apt install build-essential gcc-14 g++-14 cmake libnetcdf-dev zlib1g-dev libhdf5-dev python3 python3-netcdf4 python3-numpy git' > "$OUT/apt-install.log" 2>&1 || { tail -30 "$OUT/apt-install.log"; exit 1; }
      step clone; clone
      for f in cpu:ON cpu-sp:OFF; do
        b=build-${f%:*}
        step "build $b"
        doc INSTALL.md "cmake -S . -B $b -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=${f#*:}" "${CC14[@]}" > "$OUT/$b.log" 2>&1 || { tail -40 "$OUT/$b.log"; exit 1; }
        doc INSTALL.md "cmake --build $b -j \"\$(nproc)\"" >> "$OUT/$b.log" 2>&1 || { grep -m20 -B2 -A8 'error' "$OUT/$b.log" | cut -c1-300; tail -20 "$OUT/$b.log"; exit 1; }
        grep -m1 'CMAKE_CXX_COMPILER:' "$b/CMakeCache.txt"
      done
      step "unit tests"
      doc INSTALL.md 'ctest --test-dir build-cpu -L unit --output-on-failure' > "$OUT/ctest-unit.log" 2>&1 || { tail -60 "$OUT/ctest-unit.log"; exit 1; }
      tail -3 "$OUT/ctest-unit.log"
      step install
      doc INSTALL.md 'cmake --install build-cpu --prefix "$HOME/cppwrf"' > "$OUT/install.log"
      doc INSTALL.md 'cmake --install build-cpu-sp --prefix "$HOME/cppwrf"' >> "$OUT/install.log"
      doc INSTALL.md 'export PATH="$HOME/cppwrf/bin:$PATH"'
      missing=0   # the layout table of INSTALL.md 4
      for p in bin/cppwrf-cpu-fp64 bin/cppwrf-cpu-fp32 bin/cppwrf bin/cppwrf_real bin/cppwrf_ndown bin/cppwrf-run \
               bin/cppwrf-wrf bin/cppwrf-realexe bin/cppwrf-check bin/cppwrf-compare bin/cppwrf-bench bin/cppwrf-fit \
               bin/cppwrf-post bin/cppwrf-verify-obs share/cppwrf/data/wrf_schema/wrf-4.8.0.tsv share/cppwrf/tools \
               share/cppwrf/python/cppwrf share/cppwrf/verify share/cppwrf/configs share/cppwrf/examples/selftest \
               share/cppwrf/examples/quickstart share/doc/cppwrf; do
        [ -e "$HOME/cppwrf/$p" ] || { echo "install_clean: the installation lacks $p (INSTALL.md 4)" >&2; missing=1; }
      done
      [ $missing = 0 ]
      step "self-tests, from a directory outside the source tree"
      cd /
      doc INSTALL.md '$HOME/cppwrf/share/cppwrf/examples/selftest/run.sh cpu-fp64' | tee "$OUT/selftest-cpu-fp64.log"
      grep -q '^PASS: identical to the reference values' "$OUT/selftest-cpu-fp64.log"
      "$HOME/cppwrf/share/cppwrf/examples/selftest/run.sh" cpu-fp32 | tee "$OUT/selftest-cpu-fp32.log"
      grep -qF 'PASS: the run succeeded with finite values (FP32 has no reference hash)' "$DOCS/INSTALL.md"
      grep -q '^PASS: the run succeeded with finite values' "$OUT/selftest-cpu-fp32.log"
      cppwrf --version | tee "$OUT/version.txt"
      ;;
    pip)
      step "pip into a virtual environment"
      apt-get -qq install python3-venv > /dev/null   # INSTALL.md 4 names it: sudo apt install python3-venv
      grep -qF 'sudo apt install python3-venv' "$DOCS/INSTALL.md"
      clone
      doc INSTALL.md 'python3 -m venv --system-site-packages ~/cppwrf-venv'
      doc INSTALL.md '~/cppwrf-venv/bin/pip install ./python' > "$OUT/pip.log" 2>&1 || { tail -30 "$OUT/pip.log"; exit 1; }
      (cd / && ~/cppwrf-venv/bin/python -c 'import cppwrf, cppwrf.diagnostics; print("pip: cppwrf from", cppwrf.__file__)')
      ;;
    tarball)
      step "tarball"
      cd ~/CPPWRF
      doc INSTALL.md 'cmake --build build-cpu --target package' > "$OUT/package.log" 2>&1 || { tail -30 "$OUT/package.log"; exit 1; }
      ls build-cpu/cppwrf-*-cpu-fp64-linux-*.tar.gz
      cp build-cpu/cppwrf-*-cpu-fp64-linux-*.tar.gz "$OUT/"
      ;;
    tarball-run)
      step "tarball on a machine without a compiler"
      apt-get -qq update > /dev/null
      doc INSTALL.md 'apt install libnetcdf22' libgomp1 python3 python3-numpy python3-netcdf4 > "$OUT/tarball-apt.log" 2>&1 || { tail -20 "$OUT/tarball-apt.log"; exit 1; }
      if command -v gcc; then echo 'install_clean: this machine should have no compiler' >&2; exit 1; fi
      t=$(ls "$OUT"/cppwrf-*-cpu-fp64-linux-*.tar.gz)
      mkdir -p /opt/anywhere && tar -xzf "$t" -C /opt/anywhere
      top=$(ls -d /opt/anywhere/*/ | head -1)
      ls "$top"
      cd / && "$top/share/cppwrf/examples/selftest/run.sh" cpu-fp64 | tee "$OUT/selftest-tarball.log"
      grep -q '^PASS: identical to the reference values' "$OUT/selftest-tarball.log"
      ;;
    quickstart)
      step "quick start packages"
      doc QUICKSTART.md 'sudo apt install curl tcsh netcdf-bin python3-matplotlib gfortran libnetcdff-dev m4 make patch perl file' > "$OUT/apt-quickstart.log" 2>&1 || { tail -30 "$OUT/apt-quickstart.log"; exit 1; }
      grep -qF 'export CPPWRF=/path/to/CPPWRF' "$DOCS/QUICKSTART.md"
      export CPPWRF=$HOME/CPPWRF PATH=$HOME/cppwrf/bin:$PATH
      step "WPS"
      doc QUICKSTART.md 'bash "$CPPWRF/packaging/docker/build-wps.sh" ~/weather' > "$OUT/build-wps.log" 2>&1 || { tail -40 "$OUT/build-wps.log"; exit 1; }
      ls ~/weather/wps
      step "static data"
      doc QUICKSTART.md 'cd ~ && curl -fLO https://www2.mmm.ucar.edu/wrf/src/wps_files/geog_low_res_mandatory.tar.gz'
      doc QUICKSTART.md 'tar -xzf geog_low_res_mandatory.tar.gz'
      rm -f geog_low_res_mandatory.tar.gz
      grep -qF 'Then use `WPS_DIR=~/weather/wps`, `WRF_DIR=~/weather/wrf` and `GEOG_DIR=~/WPS_GEOG_LOW_RES` below.' "$DOCS/QUICKSTART.md"
      export WPS_DIR=~/weather/wps WRF_DIR=~/weather/wrf GEOG_DIR=~/WPS_GEOG_LOW_RES
      step "the forecast (MODE=cpu-fp32)"
      grep -qF 'MODE=gpu-fp32 "$CPPWRF/examples/quickstart/run.sh" ~/qs        # or MODE=cpu-fp64, gpu-fp64' "$DOCS/QUICKSTART.md"
      df -h ~ | tail -1
      MODE=cpu-fp32 REQUIRE_MAP=1 "$CPPWRF/examples/quickstart/run.sh" ~/qs 2>&1 | tee "$OUT/quickstart.log"
      cd ~/qs/run
      doc QUICKSTART.md 'grep -q "SUCCESS COMPLETE WRF" rsl.out.0000 && echo done'
      test -s slp_t2_d01.png && cp slp_t2_d01.png rsl.out.0000 namelist.input "$OUT/"
      doc QUICKSTART.md 'cppwrf-check namelist.input' > "$OUT/cppwrf-check.log" 2>&1 || { cat "$OUT/cppwrf-check.log"; exit 1; }
      tail -3 "$OUT/cppwrf-check.log"
      ls -l wrfout_d01_*
      rm -rf ~/qs ~/weather ~/WPS_GEOG_LOW_RES
      ;;
    verify)
      step "verify_my_machine --quick"
      cd ~/CPPWRF
      doc VERIFY.md 'bash tools/verify/verify_my_machine.sh --quick' > "$OUT/verify.log" 2>&1 || { tail -40 "$OUT/verify.log"; cp build-verify/cppwrf_verify_report.txt "$OUT/" 2>/dev/null; exit 1; }
      tail -5 "$OUT/verify.log"
      cp build-verify/cppwrf_verify_report.txt "$OUT/"
      ;;
    spack)
      step "Spack ${SPACK_VERSION:=v1.2.2}"
      apt-get -qq update > /dev/null
      apt-get -qq install build-essential gfortran python3 git curl ca-certificates file patch unzip bzip2 xz-utils > "$OUT/apt-spack.log" 2>&1 || { tail -20 "$OUT/apt-spack.log"; exit 1; }
      git clone -q --depth=2 -b "$SPACK_VERSION" https://github.com/spack/spack.git ~/spack
      set +u; . ~/spack/share/spack/setup-env.sh; set -u
      clone
      doc INSTALL.md 'spack repo add packaging/spack'
      spack spec -I cppwrf +cuda cuda_arch=89 precision=single > "$OUT/spack-spec-cuda.log" 2>&1 || { tail -30 "$OUT/spack-spec-cuda.log"; exit 1; }
      grep -qF 'spack install cppwrf +cuda cuda_arch=89 precision=single' "$DOCS/INSTALL.md"
      head -2 "$OUT/spack-spec-cuda.log" | cut -c1-200
      # The documented form, at the commit under test instead of the release tag.
      grep -qF 'spack install cppwrf precision=double' "$DOCS/INSTALL.md"
      spack install --fail-fast "cppwrf@git.$SHA=main" precision=double > "$OUT/spack-install.log" 2>&1 || { tail -60 "$OUT/spack-install.log"; exit 1; }
      tail -3 "$OUT/spack-install.log"
      set +u; spack load cppwrf; set -u
      cd /
      doc INSTALL.md '"$(spack location -i cppwrf)"/share/cppwrf/examples/selftest/run.sh cpu-fp64' | tee "$OUT/selftest-spack.log"
      grep -q '^PASS: identical to the reference values' "$OUT/selftest-spack.log"
      ;;
    cuda)
      step "packages ($os, CUDA $(nvcc --version | sed -n 's/.*release \([0-9.]*\).*/\1/p'))"
      doc INSTALL.md 'sudo apt update' > "$OUT/apt-update.log"
      doc INSTALL.md 'sudo apt install build-essential gcc-14 g++-14 cmake libnetcdf-dev zlib1g-dev libhdf5-dev python3 python3-netcdf4 python3-numpy git' > "$OUT/apt-install.log" 2>&1 || { tail -30 "$OUT/apt-install.log"; exit 1; }
      clone
      # INSTALL.md 8: without a GPU, list the architectures
      grep -qF -- '-DCMAKE_CUDA_ARCHITECTURES=89' "$DOCS/INSTALL.md"
      for f in gpu-dp:ON gpu:OFF; do
        b=build-${f%:*}
        step "build $b (sm_${CUDA_ARCH:=75})"
        doc INSTALL.md "cmake -S . -B $b -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=${f#*:}" "-DCMAKE_CUDA_ARCHITECTURES=$CUDA_ARCH" "${CC14[@]}" > "$OUT/$b.log" 2>&1 || { tail -40 "$OUT/$b.log"; exit 1; }
        doc INSTALL.md "cmake --build $b -j \"\$(nproc)\"" >> "$OUT/$b.log" 2>&1 || { grep -m20 -B2 -A8 'error' "$OUT/$b.log" | cut -c1-300; tail -20 "$OUT/$b.log"; exit 1; }
      done
      step install
      cmake --install build-gpu-dp --prefix "$HOME/cppwrf" > "$OUT/install.log"
      cmake --install build-gpu --prefix "$HOME/cppwrf" >> "$OUT/install.log"
      grep -qF '# and build-gpu-dp, build-gpu: one prefix holds them all' "$DOCS/INSTALL.md"
      for x in cppwrf-gpu-fp64 cppwrf-gpu-fp32; do "$HOME/cppwrf/bin/$x" --version; done
      ;;
    *) echo "install_clean: unknown step $s" >&2; exit 2 ;;
  esac
done
step "done: $*"
