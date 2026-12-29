# CPPWRF User Guide

CPPWRF is a C++20 / CUDA port of the WRF-ARW model v4.8.0: the dynamical core, the physics schemes listed below,
static and moving nests, `real.exe` (`cppwrf_real`) and `ideal.exe`. It reads WRF's inputs (`namelist.input`, `wrfinput_d0N`,
`wrfbdy_d01`, `wrflowinp_d0N`, WRF's `run/` tables) and writes WRF's `wrfout_d0N`, `wrfrst_d0N` and `auxhist3`
files. This guide takes you from WRF's inputs to `wrfout` files: building, the end-to-end example, the translator
of `namelist.input`, every supported option with its WRF name, the options that are rejected and why, GPU builds,
determinism, restarts, nests and the output streams.

---

## Table of Contents
1. [What CPPWRF Is](#1-what-cppwrf-is)
2. [Quick Start](#2-quick-start)
3. [Building CPPWRF](#3-building-cppwrf)
   - [Prerequisites](#prerequisites)
   - [Builds](#builds)
   - [CMake Options](#cmake-options)
   - [Required Flags and Determinism](#required-flags-and-determinism)
4. [From WRF Inputs to wrfout](#4-from-wrf-inputs-to-wrfout)
   - [End-to-End Example (GFS, WPS, cppwrf_real, cppwrf)](#end-to-end-example-gfs-wps-cppwrf_real-cppwrf)
   - [Running from a WRF Run Directory](#running-from-a-wrf-run-directory)
   - [Translating WRF Namelists (`wrf2cppwrf.py`)](#translating-wrf-namelists-wrf2cppwrfpy)
   - [Command Line and Environment](#command-line-and-environment)
   - [Idealized Cases](#idealized-cases)
5. [Supported WRF Options](#5-supported-wrf-options)
   - [Suite checks per option](#suite-checks-per-option)
   - [Verified combinations](#verified-combinations)
   - [Rejected Options and Why](#rejected-options-and-why)
6. [Nested Domains](#6-nested-domains)
7. [GPU Runs](#7-gpu-runs)
8. [Configuration Reference (INI Keys)](#8-configuration-reference-ini-keys)
9. [Outputs & Data Formats](#9-outputs--data-formats)
   - [Native Format](#native-format)
   - [WRF NetCDF Output](#wrf-netcdf-output)
   - [Offline One-Way Nesting (ndown)](#offline-one-way-nesting-ndown)
   - [Output Streams](#output-streams)
   - [Restart Files & Resuming Simulations](#restart-files--resuming-simulations)
10. [Verification & Validation](#10-verification--validation)
11. [Performance](#11-performance)

---

## 1. What CPPWRF Is

CPPWRF follows WRF v4.8.0 statement by statement. In verified configurations, the CPU and CUDA FP64 builds
match WRF v4.8.0 real\*8 (gfortran 14.2, glibc 2.41, one process, `-r8` or `-r8 -fdefault-double-8` as noted) at tolerance 0.
CPU and default CUDA FP32 identity match WRF v4.8.0 default real\*4 (gfortran 14.2, glibc 2.41, one process) in the [FP32 case list](FP32_IDENTITY.md).
Fast CUDA FP32 uses FMA contraction and CUDA math. See [FP32_ACCURACY.md](FP32_ACCURACY.md) for its error norms.

For v1.8.6, the full CPU CI on GitLab of the release candidate <!-- fact:candidate -->8f84774d<!-- /fact --> (pipeline <!-- fact:cpu_ci_pipeline -->3231443557<!-- /fact -->): <!-- fact:suite_checks -->1,175<!-- /fact --> suite checks, <!-- fact:suite_wrf_checks -->1,173<!-- /fact --> of them against WRF at tolerance 0 and
<!-- fact:suite_self_checks -->2<!-- /fact --> CPPWRF self-consistency checks, <!-- fact:files_checks -->44<!-- /fact --> output-file and <!-- fact:idealfiles_checks -->14<!-- /fact --> ideal-file checks, <!-- fact:diff_tests -->58<!-- /fact --> differential tests and
<!-- fact:ctest -->119 / 122<!-- /fact --> ctest tests of the CPU FP64 / FP32 builds. CUDA FP32 identity: <!-- fact:gpu_id_checks -->50/50<!-- /fact --> checks at tolerance 0 on
<!-- fact:gpu_id_host -->an NVIDIA GeForce RTX 5070 Ti (sm_120, nvcc 13.1.115)<!-- /fact -->. CUDA FP64: <!-- fact:gpu_dp_checks -->217/217<!-- /fact --> `cuda_dp` legs on <!-- fact:gpu_dp_host -->an NVIDIA GeForce RTX 5070 Ti (sm_120, nvcc 13.1.115)<!-- /fact -->,
<!-- fact:gpu_dp_wrf_checks -->217<!-- /fact --> of them against WRF real\*8 at tolerance 0.
The pipeline's last job, which collects the results, got no runner; its script was run by hand on the artifacts of the 50
finished jobs. The GPU run is not the whole CUDA suite: it has the cases that reach the device code changed since 1.8.5
(Noah-MP in both builds, Thompson in FP64) and some others. 42 `cuda_dp` legs that reach that code were not run (40 use both Noah-MP
and Thompson, `restart_nmp1_fp64_cuda` Noah-MP only, `real_p6_r8_fp64_cuda_t1x3` Thompson only; their WRF data are in the
legacy tars `v05_files_data.tar` and `v05_files_links.tar`); they last passed with the earlier code. On the CPU, 3 of the
42 configurations passed in the CI above and the other 39, slow cases, in a separate run of `8f84774d` (GitHub run 51114311905).
The sm_120 machine instructions of all other kernels are those of 1.8.5 (constant tables and host code were not
compared); the cases not run rest on the 1.8.5 and earlier GPU proofs.
Details: [RELEASE_NOTES.md](RELEASE_NOTES.md#186-verification).

For v1.8.5, the full CPU CI of cc5a6682 (a documentation-only update to `83491c91`, the commit of the GPU runs) passed (pipeline 3222184327: 1,164 suite checks, 1,162 of them against WRF at tolerance 0 and
2 CPPWRF self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests and
111 / 114 ctest tests of the CPU FP64 / FP32 builds). CUDA FP32 identity: 419/419 checks at tolerance 0 on
a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115), the whole identity suite. CUDA FP64: 557 of 558 attempted `cuda_dp` legs passed (557/558; RRTMG longwave or
shortwave, `cldovrlp` 0 to 5, day and night starts, the 10 drop-in RRTMG legs that did not run for 1.8.4 and the 18 new
shortwave arms) on the same GPU, a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115):
556 against WRF real\*8 at tolerance 0 and 1 restart self-consistency check. Of the 563 RRTMG legs, five were omitted and `real_d0_r8_fp64_cuda_chain` failed because matching WRF reference frames were unavailable
(`real_su2_r8_fp64_cuda`, `real_d0v_r8_fp64_cuda_t3x2`, `restart_mynn_fp64_cuda`, `restart_mynnsf1_fp64_cuda` and
`restart_mynnsf2_fp64_cuda` omitted; their WRF references are in `v05_files_data.tar`, which the 1.8.5 GPU run did not
load). All six passed in 1.8.4. 1.8.5's model source changes are in RRTMG
shortwave only, so the 182 `cuda_dp` legs that run no RRTMG rest on the earlier proofs of that unchanged code (1.8.3
and 1.8.2). No sm_120 or A100 GPU ran in the 1.8.5 proof. Details: [RELEASE_NOTES.md](RELEASE_NOTES.md#185-verification).

For v1.8.4, the full CPU CI of the release candidate d1ec3dcc passed (pipeline 3196437918: 1,164 suite checks, 1,162 of them against WRF at tolerance 0 and
2 CPPWRF self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests and
108 / 111 ctest tests of the CPU FP64 / FP32 builds). CUDA FP32 identity: 403/403 checks at tolerance 0 on
a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115), the whole identity suite. CUDA FP64: 535/535 `cuda_dp` legs, 535 of the 545 that run RRTMG longwave or
shortwave (`cldovrlp` 0 to 5, day and night starts), passed on the same GPU, a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115):
534 against WRF real\*8 at tolerance 0 and 1 restart self-consistency check. The 10 drop-in RRTMG legs
did not run for 1.8.4 and passed in 1.8.5. 1.8.4's model source changes are in RRTMG only, so the 182 `cuda_dp` legs that run no
RRTMG rest on the earlier proofs of that unchanged code (1.8.3 and 1.8.2). No sm_120 or A100 GPU ran in the 1.8.4 proof. Details: [RELEASE_NOTES.md](RELEASE_NOTES.md#184-verification).

For v1.8.3, the full CPU CI of the release candidate fd7c0678 passed (pipeline 3189163349: 1,164 suite checks, 1,162 of them against WRF at tolerance 0 and
2 CPPWRF self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests and
104 / 107 ctest tests of the CPU FP64 / FP32 builds). CUDA FP32 identity: 403/403 checks at tolerance 0 on
a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115); 1.8.3 changes that build's RRTMG shortwave form (the same bits), so this run, not 1.8.2's, covers
it. CUDA FP64: the 32/32 `cuda_dp` legs added or changed in 1.8.3 passed on a Colab A100 (NVIDIA A100-SXM4-40GB, sm_80, nvcc 13.1.115):
30 against WRF real\*8 at tolerance 0, 2 restart self-consistency checks; 1.8.3 leaves the CUDA FP64 build's
device code as in 1.8.2 (the one changed file with device code, `src/phys/ra_rrtmg_sw/rrtmg_sw_batch.cpp`, keeps
1.8.2's form in that build), so 1.8.2's proof covers the other `cuda_dp` cases. After the release the CUDA FP32 identity build at `fd7c0678` also passed
403/403 checks at tolerance 0 on a Colab G4 (NVIDIA RTX PRO 6000 Blackwell Server Edition, sm_120, nvcc 13.1.115); the CUDA FP64 build did not run on sm_120 for 1.8.3.
Details: [RELEASE_NOTES.md](RELEASE_NOTES.md#183-verification).

For v1.8.2, the full CPU CI of the release candidate `8196fa7f` passed (GitLab pipeline 3177591354: 1,127 suite
checks, 58 differential tests, 100 / 103 ctest tests of the CPU FP64 / FP32 builds; the full CPU CI passed again at
`1e91a5e5`, the last commit that changes code, tools or data, pipeline 3184323397: the same 1,127 suite checks, 1,125
against WRF at tolerance 0 and 2 CPPWRF self-consistency checks, and 101 / 104 ctest tests with the claims-table test
`claims_tool`; no commit after `8196fa7f` changes model source, and later commits change docs only), and all 354 CUDA FP32 identity
checks passed at tolerance 0 on a Colab L4 (sm_89, nvcc 13.1.115). All 697 CUDA FP64
checks are credited at tolerance 0 across a Colab G4 and a Colab T4 (the G4 run's own summary: 695 passed, 2 failed;
credited: 686 on the G4, RTX PRO 6000 Blackwell, sm_120, and 11 rerun on the T4, sm_75, after a data-staging error of
the GPU runner); 1.8.2 changed device code that every configuration runs, so these runs, not
the CUDA FP64 results of 1.8.1 and 1.8.0 below, cover it. The fast CUDA FP32 build was outside the 1.8.2 proof. Details:
[1.8.2 verification](RELEASE_NOTES.md#182-verification).

For v1.8.1 (`62a5e233`), the full CPU CI of the release commit passed (GitLab pipeline 3162090268: 1,037 suite
checks, 58 differential tests, 94 / 96 ctest tests of the CPU FP64 / FP32 builds), and the documented install routes
passed on clean machines (`install_clean.yml` run 47743927524, 5 of 5 jobs). On GPUs, the 33 CUDA FP64 cases that
reach 1.8.1's changed device `atan2` passed on an RTX PRO 6000 Blackwell (sm_120; 18 of them also on a Colab T4,
sm_75), and 22/22 CUDA FP32 identity cases on a Colab T4 (NWP1 1 h also on sm_120), at tolerance 0; the v1.8.0
results below hold for the device code 1.8.1 did not change. The fast CUDA FP32 build is not part of the 1.8.0 or
1.8.1 GPU proofs. Details: [1.8.1 verification](RELEASE_NOTES.md#181-verification).

For v1.8.0, the full CPU CI of the release commit passed (its run is linked in the GitHub release notes). A Colab
A100 80 GB (sm_80, nvcc 13.1.115) at `de4a62d6`, `fd22ab86` and `f8bcafef` (the release's `src/` and build files are
those of `f8bcafef`) passed 695/695 CUDA FP64 checks and 248/248 CUDA FP32 identity checks of the release at tolerance
0. A Colab G4 (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) at `0de58c78`, before the RRTMG longwave band-sweep
default and the late FP32 and nest fixes, passed 680/680 CUDA FP64 and 228/228 CUDA FP32 identity checks; the full GPU
suite of the release code has not run on sm_120. The fast CUDA FP32 build is not part of the 1.8.0 GPU proof (its last
results are 1.7.4's: 47/47 checks).

For v1.7.4, the full CPU CI of the release commit passed (its run is linked in the GitHub release notes). A Colab G4
(RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) at `027eeb3b` passed 628/628 CUDA FP64 checks and 176/176 CUDA FP32
identity checks at tolerance 0, and 47/47 fast CUDA FP32 checks; at `2cc2787e` the 3 CUDA FP64 cases added after it
passed, 631/631 CUDA FP64 checks of the release in all.

For v1.7.3, the full CPU CI of the release commit passed (its run is linked in the GitHub release notes). A Colab G4
(RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) at `a0b976b5`, the release's device code, passed 593/593 CUDA FP64
checks and 151/151 CUDA FP32 identity checks at tolerance 0, and 47/47 fast CUDA FP32 checks.

For v1.7.2, the full CPU CI of the release commit passed (its run is linked in the GitHub release notes). GCP G4 at `2cfc7559` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115; the release's
device code) passed 560/560 CUDA FP64 checks and 136/136 CUDA FP32 identity checks at tolerance 0, and fast CUDA
FP32 47/47 checks at suite tolerances.

For v1.7.1, the full CPU CI of the release commit passed (its run is linked in the GitHub release notes). GCP G4 at `74a6f2e0` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115; the release's
device code) passed 533/533 CUDA FP64 checks and 107/107 CUDA FP32 identity checks at tolerance 0, and fast CUDA
FP32 47/47 checks at suite tolerances.

For v1.7.0 at `1884e3fa`, CPU CI passed 40/40 jobs
([run 46543352972](https://github.com/Xassemblianist/cppwrf-data/actions/runs/46543352972)). Colab G4 at `1884e3fa`
(RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) passed 533/533 CUDA FP64 checks (509 cases and 24 restart checks)
and 95/95 CUDA FP32 identity checks at tolerance 0. Fast CUDA FP32 passed 47/47 checks at suite tolerances.
See [STATUS.md](STATUS.md) for the current coverage and [MPI.md](MPI.md) for the layouts verified on one node.

The design (one source for CPU and GPU kernels, the physics driver, the nests) is described in
[PHYSICS_SUITE.md](PHYSICS_SUITE.md), [PHYSICS_DRIVER.md](PHYSICS_DRIVER.md), [NESTING.md](NESTING.md) and [NEST_NUMERICS.md](NEST_NUMERICS.md).

---

## 2. Quick Start

```bash
git clone https://github.com/Xassemblianist/CPPWRF.git cppwrf && cd cppwrf
# CPU build, FP64 (Debian / Ubuntu: apt install build-essential cmake libnetcdf-dev zlib1g-dev libhdf5-dev python3-netcdf4 python3-numpy)
cmake -S . -B build-cpu -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON
cmake --build build-cpu -j "$(nproc)"
ctest --test-dir build-cpu -L unit --output-on-failure

# an analytic case that needs no input: the Straka density current (900 s); output in out/straka
build-cpu/cppwrf configs/straka.ini

# WRF's em_quarter_ss supercell, initialised as WRF's ideal.exe does from WRF's own input_sounding
# (WRF_SRC: WRF v4.8.0's source tree; WRF does not need to be built)
build-cpu/cppwrf configs/wrf_quarter_ss.ini --set case.sounding_file=$WRF_SRC/test/em_quarter_ss/input_sounding
```

A real-data forecast from the GFS analysis to wrfout files is the
[end-to-end example](#end-to-end-example-gfs-wps-cppwrf_real-cppwrf):
`examples/quickstart/run.sh` (WPS, `cppwrf_real`, the translator and the model).

These commands, the GPU builds and the end-to-end example were run from a clean source tree on a Google Colab G4
runtime (AMD EPYC 9B45, NVIDIA RTX PRO 6000 Blackwell) with `tools/colab/colab_quickstart.sh`, which also checks that
the GPU FP64 output of the example equals the CPU FP64 output bit for bit.

---

## 3. Building CPPWRF

### Prerequisites
- A C++20 compiler: g++ 11 to 14 are tested (the suite uses Debian 13's g++ 14)
- CMake >= 3.24
- OpenMP
- NetCDF-C with its headers (`libnetcdf-dev`); NetCDF-4 / HDF5 support for compressed output
- Python 3 with `netCDF4` and `numpy` for the tools (`tools/wrf2cppwrf.py` itself needs only the standard library)
- *(GPU builds)* the NVIDIA CUDA Toolkit >= 12.1 and an NVIDIA GPU of compute capability 7.0 or later (tested: sm_75, sm_80, sm_89, sm_120)

### Builds
One source tree gives five builds; build directories are independent.

```bash
# CPU, FP64
cmake -S . -B build-cpu -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON
cmake --build build-cpu -j "$(nproc)"

# GPU, FP32 (default identity mode)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF
cmake --build build -j "$(nproc)"

# GPU, FP64
cmake -S . -B build-gpu-dp -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=ON
cmake --build build-gpu-dp -j "$(nproc)"

# CPU, FP32
cmake -S . -B build-cpu-sp -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=OFF
cmake --build build-cpu-sp -j "$(nproc)"

# GPU, FP32 fast mode (opt-in: FMA contraction, CUDA's math, docs/FP32_ACCURACY.md; deprecated in 1.8.0, removed in 1.9.0)
cmake -S . -B build-gpu-sp-fast -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF \
  -DCPPWRF_CUDA_FP32_IDENTITY=OFF
cmake --build build-gpu-sp-fast -j "$(nproc)"
```

Each build makes `cppwrf` (the model), `src/init_real/cppwrf_real` (real.exe),
`src/init_real/cppwrf_ndown` (ndown.exe) and the unit tests. A build tree
reads `data/` (the RRTMG tables and the WRF I/O schema) from the source tree it was built from; `cmake --install`
copies the data next to the installed binaries, which find it from their own location ([INSTALL.md](INSTALL.md)), and the
environment variable `CPPWRF_DATA_DIR` overrides both.

### CMake Options
| CMake Option | Default | Description |
|---|---|---|
| `CMAKE_BUILD_TYPE` | `Release` | `Release` (-O3), `RelWithDebInfo`, `Debug`; the values do not depend on it |
| `CPPWRF_DOUBLE` | `OFF` | `ON`: `real` is `double` in the dynamics and physics (FP64); `OFF`: FP32 |
| `CPPWRF_ENABLE_CUDA` | `ON` when a CUDA compiler is found | Build the CUDA backend (one GPU) instead of the OpenMP CPU backend |
| `CMAKE_CUDA_ARCHITECTURES` | `native` | The GPU of the build machine; e.g. `80;89;120` for other GPUs |
| `CPPWRF_NATIVE` | `ON` | Release builds: `-march=native`; `OFF` for portable binaries (same values either way) |
| `CPPWRF_PORTABLE_LIBMVEC` | `ON` | glibc's vector `log` / `log10` as on Intel CPUs, on every x86-64 CPU (the WRF references are Intel-made) |
| `CPPWRF_LIBMVEC_VENDOR` | `intel` | Select `intel` or `amd` reciprocal tables. See [STATUS.md](STATUS.md) for CPU cases and NVIDIA table checks. HIP was last compiled in full for 1.3.0 (ROCm 6.4.1) and has not run on an AMD GPU. |
| `CPPWRF_CUDA_GLIBC_MATH` | `ON` | CUDA FP64: glibc's math functions on the device (used for the exact reference checks); `OFF`: CUDA's math library |
| `CPPWRF_CUDA_FP32_IDENTITY` | `ON` | CUDA FP32 only: `ON` (default) gives the CPU FP32 build's results bit for bit (WRF real\*4's on [FP32_IDENTITY.md](FP32_IDENTITY.md)'s cases): no FMA contraction, glibc's float and double math on the device. `OFF`: the opt-in fast FP32 build (FMA contraction, CUDA's math; [FP32_ACCURACY.md](FP32_ACCURACY.md)); deprecated in 1.8.0, to be removed in 1.9.0; excluded from release GPU proofs since 1.8.0 (see [STATUS.md](STATUS.md)). |
| `CPPWRF_MPI` | `OFF` | `ON`: the program runs as MPI ranks under `mpirun` (needs an MPI library with its C API, e.g. MPICH or Open MPI; section 7, "Tiles and MPI ranks"); `OFF`: no MPI header or library is used |
| `CPPWRF_DIFF_TESTS` | `OFF` | Register the differential tests against WRF's compiled Fortran (need a WRF build, `WRF_DIR`) |

### Required Flags and Determinism
CPU FP64 builds give WRF v4.8.0 real\*8's results bit for bit only with these flags; the CMake files set or
enforce them:

- **`-ffp-contract=off`** on every C++ source, in every build type and after `CMAKE_CXX_FLAGS` (and
  `-Xcompiler=-ffp-contract=off` for nvcc's host code). g++'s default is `-ffp-contract=fast`: with an FMA
  target (`-march=native`, `-march=skylake`) it fuses `a*b + c` into one rounding, which WRF's gfortran build
  (x86-64 without `-march`, so no FMA instructions) never does.
- **No fast-math:** `-Ofast`, `-ffast-math`, `-funsafe-math-optimizations`, `-fassociative-math`,
  `-freciprocal-math`, `-ffinite-math-only` and `-ffp-contract=fast|on` in `CMAKE_CXX_FLAGS` are a configure
  error. They reorder sums and products and let g++ call glibc's vector math functions in other loops than
  WRF does. In CUDA builds `--use_fast_math`, `-ftz=true`, `-prec-div=false` and `-prec-sqrt=false` in
  `CMAKE_CUDA_FLAGS` are an error too.
- **Optimisation level and instruction set** do not change the values (without fast-math g++ keeps every
  operation's order, and vectorised code rounds as scalar code): Release uses `-O3` and, with
  `CPPWRF_NATIVE=ON`, `-march=native`. The verification VMs build with `-DCPPWRF_NATIVE=OFF
  -DCMAKE_CXX_FLAGS="-march=skylake -mtune=skylake"`.
- **The WRF reference** must be WRF's own GNU serial build: `configure` option for gfortran (serial),
  `FCOPTIM = -O2 -ftree-vectorize -funroll-loops`, `-fdefault-real-8` (`-fdefault-real-8 -fdefault-double-8`
  for Thompson and MYNN), no `-march`, no OpenMP, with gfortran 14.2 and glibc 2.41 (Debian 13). Another
  gfortran version vectorises other loops (glibc libmvec), and `-march=native` lets gfortran contract FMAs.
- **Machine:** a portable build can use x86-64 (SSE2) or aarch64. The x86-64 reference builds use glibc 2.41. glibc's vector `log` / `log10` round differently on AMD
  EPYC than on Intel (an approximate reciprocal, `rcpps`), so WRF differs between the two; the references are
  Intel-made, and CPPWRF computes these two functions as libmvec does on Intel on every x86-64 CPU (CMake option
  `CPPWRF_PORTABLE_LIBMVEC`, default ON; OFF calls the machine's libmvec, which reproduces Intel-made references
  only on Intel). To match a WRF that was built and run without any preload on an AMD CPU, build with
  `-DCPPWRF_LIBMVEC_VENDOR=amd`: see [STATUS.md](STATUS.md) for the CPU comparisons and NVIDIA table checks. HIP was last compiled in full for 1.3.0 (ROCm 6.4.1) and has not run on an AMD GPU. The
  tested CPUs have only two tables, one for Intel (Comet Lake, Emerald Rapids, Granite Rapids) and one for AMD
  (Zen 3, Zen 4, Zen 5). Older generations (AMD Zen 2 and earlier, Intel before Comet Lake) were not tested. The
  suite's references stay Intel-made, so an AMD-mode build fails the suite where these functions matter. A
  differential test (`ctest -L diff`) of an AMD-mode build links WRF's objects to the AMD functions too
  (`CPPWRF_LIBMVEC_VENDOR` in its environment, tests/phys/wrf_fortran.sh).
- **Threads:** the CPU result does not depend on `OMP_NUM_THREADS`. Every kernel writes its own grid
  points, the radiation columns are independent (McICA seeds from each column's pressures), and the solution
  has no floating-point sums over the domain: the w_damping CFL maxima of the adaptive time step and the
  `diag.csv` sums use `Reducer`, which sums each level in a fixed order
  and then the levels in order, whatever the thread count.
- **CUDA:** nvcc's defaults (`-prec-div=true`, `-prec-sqrt=true`, `-ftz=false`). The exact FP64 cases in [STATUS.md](STATUS.md) use `--fmad=false` in every
  kernel and glibc's libm / libmvec algorithms on the device (`CPPWRF_CUDA_GLIBC_MATH`, default ON; OFF uses
  CUDA's math library, which agrees with WRF to roundoff). See [STATUS.md](STATUS.md) for the FP64 verification results and timing conditions. The
  default FP32 build (`CPPWRF_CUDA_FP32_IDENTITY=ON`, default) has `--fmad=false` everywhere and glibc's float and
  double functions on the device: the CPU FP32 build's results, bit for bit ([FP32_IDENTITY.md](FP32_IDENTITY.md)). The opt-in fast
  FP32 build (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`) uses CUDA's math library and contracts FMAs (`--fmad=true`) in the
  dynamics, in Kessler, WSM3 / 5 / 6 and WDM6 (physics_coupling.cpp), in the schemes with their own source files
  (KF, multi-scale KF, YSU, MYJ, QNSE, the revised MM5 / Eta / QNSE surface layers, Noah, Noah-MP) and in
  radiation.cpp (Dudhia shortwave); CMakeLists.txt still builds with `--fmad=false` RRTMG's LW / SW batch kernels,
  Thompson, Morrison, P3, NSSL and the suite, surface, PBL, cumulus and FDDA drivers, and so the header-only schemes
  compiled in those drivers (e.g. MYNN, ACM2, BouLac, Grell-Freitas, Grell-3D, Tiedtke, New Tiedtke, BMJ, RUC, the
  slab, the MYNN and Pleim-Xiu surface layers). It agrees with WRF's single-precision run to roundoff.

---

## 4. From WRF Inputs to wrfout

A CPPWRF real-data run needs what wrf.exe needs: `namelist.input`, `wrfinput_d0N` and `wrfbdy_d01` (from WRF's
real.exe or from `cppwrf_real`), `wrflowinp_d0N` with `sst_update = 1`, `wrffdda_d0N` with `grid_fdda = 1` or `2`, and the table files of WRF's `run/`
directory. The RRTMG tables come with CPPWRF (`data/rrtmg`); everything else is read from WRF's `run/` directory, so
download WRF v4.8.0's source (WRF itself does not need to be built).

### End-to-End Example (GFS, WPS, cppwrf_real, cppwrf)

By default, `examples/quickstart/run.sh` makes a 3-hour GFS forecast on one 150 x 130 grid at 15 km
over the southeastern United States. Both namelists in `examples/quickstart/` set `max_dom = 1`.
The grid comes from WPS 4.6 and the physics from WRF v4.8.0's `test/em_real/namelist.input`
(`physics_suite = 'CONUS'` with Thompson, Tiedtke, MYJ, the Eta surface layer, Noah and RRTMG,
`diff_opt 2`, `km_opt 4`, `gwd_opt 1`, `fractional_seaice 1`). See [Quick start](QUICKSTART.md)
for the optional 220 x 214 two-way nest at 5 km, verified with CONUS in FP64 only.

You need:
- a built WPS (4.6; its `geogrid.exe`, `ungrib.exe`, `metgrid.exe` and their `GEOGRID.TBL`, `METGRID.TBL`,
  `Vtable.GFS`);
- WPS's low-resolution static data (`geog_low_res_mandatory.tar.gz` from the WPS download page, unpacked:
  `WPS_GEOG_LOW_RES`);
- WRF v4.8.0's source tree (for the tables of `run/`);
- a CPPWRF build and Python 3 with `netCDF4`; internet access for two GFS files (about 500 MB each).

```bash
export WPS_DIR=/path/to/WPS WRF_DIR=/path/to/WRF-4.8.0 GEOG_DIR=/path/to/WPS_GEOG_LOW_RES
export CPPWRF_BUILD=build-cpu OMP_NUM_THREADS=$(nproc)
examples/quickstart/run.sh ~/qs
```

The script runs, in `~/qs`:

1. **WPS** (`~/qs/wps`): downloads the GFS 0.25-degree analysis and 3 h forecast of 2026-10-12 00 UTC (NOAA's open
   data on AWS; `GFS_DATE` and `GFS_CYCLE` choose another run and update both namelists), and runs
   `geogrid.exe`, `ungrib.exe` (Vtable.GFS) and `metgrid.exe`: `met_em.d01.*`.
2. **cppwrf-realexe** (`~/qs/run`): sets the dates, `num_metgrid_levels` and `num_land_cat` of `namelist.input`
   from the met_em files (real.exe stops when they differ), links `met_em.d0*.nc` into the directory and runs the
   drop-in real.exe `cppwrf-realexe` (`--precision float` for an FP32 `MODE`), which writes `wrfinput_d01`
   and `wrfbdy_d01` as WRF's real.exe would (identical files, [REAL.md](REAL.md)). WRF's own `real.exe`
   can be used instead.
3. **cppwrf-wrf**: links the files of WRF's `run/` directory next to the inputs (as for wrf.exe) and runs the drop-in
   wrf.exe `cppwrf-wrf` (`--mode "$MODE"` when `MODE` is set), which translates `namelist.input` and writes
   `wrfout_d01_*` in `~/qs/run`, as wrf.exe does (one file per hour, as `frames_per_outfile = 1`).
4. **Map**: `examples/quickstart/plot.py` plots the last frame of domain 1 to `~/qs/run/slp_t2_d01.png`.

Choose the build precision supported by the case. See [PERF.md](PERF.md) for measured timings.
WRF's default namelist sets `restart_interval = 7200` (minutes): no wrfrst file is due within the
run. The script calls `cppwrf-wrf` without `--native-restart`, so it writes no native `restart_<step>.nc` either.

### Running from a WRF Run Directory

In a directory prepared for wrf.exe (`namelist.input`, `wrfinput_d0N`, `wrfbdy_d01` and the `run/` tables),
`cppwrf-wrf` is the drop-in wrf.exe: it translates `namelist.input`, runs the model and writes WRF's files where wrf.exe
writes them (`wrfout_d0N_<date>`, `wrfrst_d0N_<date>`, `auxhist3_d0N_<date>`, by `history_outname`, `rst_outname`,
`auxhist3_outname`; every domain in the run directory), with the logs `rsl.out.0000` / `rsl.error.0000` (WRF's
`Timing for main` and `Timing for Writing` lines, `d01 <date> wrf: SUCCESS COMPLETE WRF` at the end). `restart = .true.`
resumes from `wrfrst_d01_<start date>` (`rst_inname`) as wrf.exe does. An option without a port stops it at start-up
with WRF's `FATAL CALLED` block naming the option, its value and what is supported; any failure is a nonzero exit
status. `cppwrf-realexe` is the drop-in real.exe (`met_em.d0N.*` in the directory, `real_em: SUCCESS COMPLETE REAL_EM
INIT`) and `cppwrf-check namelist.input` lists, per option, whether it is ported, ignored or not ported, without
running anything (exit status 0 when CPPWRF runs the namelist):

```bash
$CPPWRF/tools/cppwrf-check namelist.input
$CPPWRF/tools/cppwrf-wrf --mode cpu-fp64 --threads $(nproc)   # or gpu-fp32, gpu-fp64
grep -q "SUCCESS COMPLETE WRF" rsl.out.0000 && ls wrfout_d0*
```

`--mode` picks the binary by what `cppwrf --version` reports (from `--exe`, `CPPWRF_EXE`, the installed `bin/`, the
source tree's `build*/` directories or `PATH`). CPPWRF's own files (the translated `run.ini`, `run.json`, `diag.csv`) go
to `cppwrf_work/`; `--set section.key=value` passes a configuration key on, `--echo` copies the log to the terminal.
The model runs as `cppwrf run.ini` does and the WRF files are byte for byte the same.

By hand, the same run is:

```bash
python3 $CPPWRF/tools/wrf2cppwrf.py namelist.input -o run.ini --format wrfout
OMP_NUM_THREADS=$(nproc) $CPPWRF/build-cpu/cppwrf run.ini --set output.dir=out
```

The translator takes the inputs (`[real] dir`) and the tables (`[phys] table_dir`) from the namelist's directory
(`--real-dir`, `--table-dir` choose others). The model reads the history and restart options it needs for the
wrfout / wrfrst files (iofields, file names, frames per file, NetCDF classic) from the `namelist.input` next to the
wrfinput file (or `output.wrf_namelist`). For results identical to WRF real\*8 use inputs of real.exe's `-r8` build
or `cppwrf_real --precision double` (the default); inputs in single precision (WRF's default build) are read too.

### Translating WRF Namelists (`wrf2cppwrf.py`)

`tools/wrf2cppwrf.py` (Python 3, standard library only) turns a WRF `namelist.input` into a CPPWRF configuration
(`.ini`, section 8):

```bash
python3 tools/wrf2cppwrf.py /path/to/namelist.input -o run.ini --format wrfout
```

| Option | Meaning |
|---|---|
| `-o FILE` | the configuration (default: standard output) |
| `--format native\|wrfout\|both` | CPPWRF's native snapshots, WRF's NetCDF files, or both |
| `--real-dir DIR` | the directory of `wrfinput_d01` / `wrfbdy_d01` (default: the namelist's) |
| `--table-dir DIR` | WRF's tables (default: the namelist's directory when it has `LANDUSE.TBL`) |
| `--case NAME` | the case for ideal runs (`em_quarter_ss`, ...; default: real, or WRF's `ideal_case`) |
| `--vortex-following` | interpret the namelist for a vortex-following WRF build (nesting option 3) |
| `--explicit-files` | write `wrfinput` / `wrfbdy` names in `[real]` |
| `--strict` | warnings are errors |

The translator reads Fortran namelist syntax (repeat counts `3*0`, `1.0d-4`, comments) and applies WRF's own
processing: `physics_suite` and its `-1` options (CONUS, tropical), check_a_mundo's resets (for example
`grav_settling` with `mp_physics = 28`, the soil layers of each land surface model), the per-domain defaults of
the Registry. It exits with status 1 and an `[ERROR]` line for every problem:

- a key that is not a WRF 4.8.0 namelist option (wrf.exe stops reading the namelist too);
- an option value that CPPWRF does not port (section 5);
- a combination that wrf.exe rejects or that would make it fail (for example a longwave scheme without a shortwave
  scheme, `ishallow = 1` without Grell-Freitas, the slab land surface with `fractional_seaice = 1`).

Options that change nothing in a CPPWRF run (WPS and real.exe options such as `num_metgrid_levels`, `dzbot`, I/O
quilting) are listed as `[INFO]` in the configuration's header. `restart = .true.` is not translated: a restart is
`--set run.restart_file=<wrfrst file>` (section 9).

An option merged below the verified tier (`data/option_tiers.txt`, [STATUS.md](STATUS.md)) gives a `[WARNING]` naming its
tier; the model runs it only with `&cppwrf allow_unverified = .true. /` in the namelist, which the translator passes
on as `[cppwrf] allow_unverified = true` (wrf.exe skips the `&cppwrf` group; `cppwrf_real` reads it too).

### Command Line and Environment

```bash
cppwrf CONFIG.ini [--set section.key=value ...]
cppwrf_real [--namelist FILE] [--met-dir DIR] [--out-dir DIR] [--precision double|float] [--schema FILE]
```

`--set` overrides a key of the configuration (`--set run.run_time=7200 --set output.dir=out2`). A key that CPPWRF
does not know is an error at start-up (`unknown configuration key ...`), so a typing error cannot be ignored.

| Variable | Meaning |
|---|---|
| `OMP_NUM_THREADS` | CPU threads (CPU builds; GPU builds use host threads for RRTM LW and the NetCDF compression). The result does not depend on it |
| `CUDA_VISIBLE_DEVICES` | the GPU of a GPU build (one GPU per run) |
| `CPPWRF_NC_THREADS` | threads that compress the NetCDF-4 chunks (default: the hardware threads, at most 64; 1: no pool; 0: HDF5's own filter); the bytes are the same |
| `CPPWRF_IO_TIMING=1` | the time of each output record |
| `CPPWRF_MEMINFO=1` | GPU builds: the device memory in use at start-up and at the end |
| `CPPWRF_DEVICE_MEMORY_MIB=N` | GPU builds: size the work buffers (column physics, RRTMG) as on a device of N MiB |
| `CPPWRF_KTIME=1` | GPU builds: time every kernel (slower; a table at the end) |
| `CPPWRF_GRAPHS=0` | GPU builds: no CUDA graphs |
| `CPPWRF_TILES=PxQ` | run the domain as P x Q tiles (overrides `run.tiles`; section 7, "Tiles and MPI ranks") |
| `CPPWRF_RANKS=PxQ` | an MPI run's layout: P patches along x times Q along y, P Q = the rank count (overrides `run.ranks`; default: the most square layout with P <= Q) |
| `CPPWRF_RANK_DEVICES=d0,d1,...` | GPU builds under MPI: node-local rank `r` selects `d[r % n]` from a list of `n` devices. By default ranks cycle through visible GPUs in local rank order, keeping the current device when only one is visible |
| `CPPWRF_GPU_AWARE_MPI=auto\|on\|off` | GPU builds under MPI: the halo exchanges hand device buffers to MPI (`on`), stage through pinned host buffers (`off`), or `auto` (default): device buffers when the MPI library reports that it takes device memory (overrides `run.gpu_aware_mpi`; [MPI.md](MPI.md) section 4) |
| `CPPWRF_HALO_STATS=1` | decomposed runs: each worker's halo exchanges, plans, messages and bytes sent at its end |
| `CPPWRF_TILE_DEVICES=d0,d1,...` | GPU builds: the device of tile t is `d[t % n]` (default: all tiles on the current GPU) |
| `CPPWRF_TILE_CHECK=1` | CPU builds: compare every launch of every time step of the tiles with a run without tiles (slow; the first point that differs names the launch, the field and the stale fields) |
| `CPPWRF_WRF_RUNS`, `CPPWRF_WRF_REF` | the WRF run and reference directories that `configs/real_*.ini` and the tests name |

### Idealized Cases
WRF's own idealized cases are initialized by a port of WRF v4.8.0's `ideal.exe`
(`dyn_em/module_initialize_ideal.F`, then what `start_em` does with its output), from the case's
WRF `input_sounding` (in WRF's `test/em_*` directories). In CPU FP64 they give WRF's (real\*8) results bit for bit:
- **`em_hill2d_x`:** flow over a 2-D bell-shaped hill (WRF `ideal_case = 1`; `configs/wrf_hill2d_x.ini`).
- **`em_quarter_ss`:** 3-D supercell with Kessler microphysics (`ideal_case = 2`; `configs/wrf_quarter_ss.ini`;
  `configs/wrf_quarter_ss_sym.ini`: symmetric walls).
- **`em_squall2d_x`, `em_squall2d_y`:** 2-D squall line with open lateral boundaries (`ideal_case = 4, 5`;
  `configs/wrf_squall2d_x.ini`, `configs/wrf_squall2d_y.ini`).
- **`em_grav2d_x`:** Straka density current (`ideal_case = 6`; `configs/wrf_grav2d_x.ini`).

The configurations name the sounding as `${CPPWRF_WRF_REF}/run_*/input_sounding`; set `case.sounding_file` to the
file of WRF's test directory instead (section 2). `wrf2cppwrf.py` also translates the `namelist.input` of an ideal
case: the namelist maps to `[domain] nx = e_we - 1`, `ny = e_sn - 1` (`ny = 1` for the x-z cases, WRF `e_sn = 3`),
`nz = e_vert - 1`, `dx`, `dy`, `ztop`, `bc_x`/`bc_y` (`&bdy_control`), `[dyn] hybrid_opt`, `etac` and
`[case] sounding_file`. As in WRF, ideal runs always use `hypsometric_opt = 1`.

CPPWRF also has analytic test cases of its own (not WRF initializations), checked by `tests/verify/verify.py`:
- **`rest_state`:** stably stratified atmosphere at rest (hydrostatic balance).
- **`warm_bubble`:** Bryan & Fritsch (2002) dry rising thermal in a neutral atmosphere.
- **`straka`:** Straka et al. (1993) cold density current.
- **`igw`:** Skamarock & Klemp (1994) inertia-gravity wave.
- **`squall2d`:** Weisman & Klemp (1982) squall line with Kessler or WSM6 microphysics.

---

## 5. Supported WRF Options

Every option below is ported from WRF v4.8.0. The values that suite cases compare with WRF, and in which builds,
restarts, nests and tiles, are listed in [Suite checks per option](#suite-checks-per-option) below (generated from
`data/claims.tsv` and checked in CI); a value not listed there is checked by column tests or was checked in one-off
runs only ([STATUS.md](STATUS.md)). Section 8 lists the common INI keys, not all of them: `tools/wrf2cppwrf.py`
translates each option of this table into its key, and the complete key list comes from the sources
(`src/cases/config_keys.cmake`). Options of `namelist.input` that this table does not name keep WRF's default, and a
non-default value is an error unless it only concerns WPS / real.exe or I/O quilting.

| WRF namelist option | Supported values |
|---|---|
| **&time_control** | |
| `run_days/hours/minutes/seconds`, `start_*`, `end_*` | any (real-data runs from the start of wrfinput) |
| `interval_seconds` | taken from wrfbdy_d01 |
| `history_interval` (`_d`, `_h`, `_m`, `_s`), `frames_per_outfile`, `history_outname` | per domain |
| `restart_interval` (minutes; in a nested run a multiple of `time_step`), `rst_outname` | NetCDF wrfrst files of every domain |
| `io_form_history`, `io_form_restart`, `io_form_input`, `io_form_boundary` | 2 (NetCDF) |
| `use_netcdf_classic` | `.false.`, `.true.` |
| `iofields_filename` | the output streams as in WRF; lines that change an input stream (wrfinput, wrflowinp) are errors |
| `p_lev_diags`, `num_press_levels`, `press_levels`, `use_tot_or_hyd_p`, `extrap_below_grnd`, `p_lev_missing`; `auxhist23_interval`, `io_form_auxhist23`, `frames_per_auxhist23`, `auxhist23_outname` | 0, 1 (pressure-level fields on auxhist23; with column physics, interval a multiple of each domain's time step (nests: one time step refused), not on moving nests, resumed only on one domain at a multiple of the interval, not with the adaptive time step or a decomposed run) |
| `z_lev_diags`, `num_z_levels`, `z_levels`, `z_lev_missing`; `auxhist22_interval`, `io_form_auxhist22`, `frames_per_auxhist22`, `auxhist22_outname` | 0, 1 (height-level fields on auxhist22; negative heights above the ground; as p_lev_diags) |
| **&dfi_control** (digital filter initialisation) | |
| `dfi_opt`, `dfi_nfilter`, `dfi_cutoff_seconds`, `dfi_bckstop_*`, `dfi_fwdstop_*`; `&dynamics.moist_adv_dfi_opt`, `km_opt_dfi`, `diff_opt_dfi`; `&domains.time_step_dfi` | `dfi_opt` 0, 2 (DDFI), 3 (TDFI) (1, DFL, is refused: its forecast's late start is not ported); `dfi_nfilter` 7 (Dolph; 0-6 column-verified only, they need `allow_unverified`); `moist_adv_dfi_opt` 0 only; one domain, one process, physics mp 0 / 6, cu 0 / 1, PBL 0 / 1, sfclay 0 / 1, LSM 0 / 2, RRTMG or none; windows of whole time steps, `time_step_dfi` = `time_step`; not `dfi_savehydmeteors`, `dfi_write_dfi_history`, `km_opt = 2` or `5`, `swint_opt = 1`, `aer_opt != 0`, `icloud` 2 / 3, the ocean models (`sf_ocean_physics` 1 / 2), WENO advection, passive tracers, tiles / MPI ranks, the adaptive time step, `do_radar_ref` / `nwp_diagnostics`, `sst_skin`, `cu_rad_feedback`, `p_lev_diags` / `z_lev_diags`, an `[ensemble]` (the model refuses these too). With `dfi_opt = 0` or on a restart (WRF then runs no DFI) every other key is inactive. `wrfinput_initialized_d01` (`dfi_write_filtered_input`) is not written. FP64 only: the FP32 build refuses it (not identical to WRF real\*4) |
| `output_diagnostics`, `auxhist3_interval`, `io_form_auxhist3`, `frames_per_auxhist3`, `auxhist3_outname` | 0, 1 (with column physics, not with the adaptive time step) |
| `auxinput4_interval`, `io_form_auxinput4`, `auxinput4_inname` | with `sst_update = 1` (wrflowinp); each domain's interval a multiple of its time step (else WRF stops at the first read: "Could not find matching time in input file"; the translation and the model refuse it) |
| **&fdda** | |
| `grid_fdda` | 0, 1 (analysis nudging toward `wrffdda_d0N`, per domain; real-data runs with column physics, not with the adaptive time step), 2 (spectral nudging, domain 1 only, FP32 builds only: see [MIGRATING_FROM_WRF.md](MIGRATING_FROM_WRF.md)) |
| `gfdda_inname`, `gfdda_interval_m`, `gfdda_end_h`, `io_form_gfdda` | the file name (`wrffdda_d<domain>` is real.exe's; WRF's default is `gfdda_d<domain>`), minutes between the analyses (> 0, a multiple of the domain's time step: as `auxinput4_interval`), the end of the nudging in hours; 2. WRF stops with `gfdda_begin_*`, `gfdda_end_y/d/m/s` or `gfdda_interval_y/d/h/s`, and so does the translation |
| `guv`, `gt`, `gq`, `fgdt`, `fgdtzero`, `if_no_pbl_nudging_uv/t/q`, `if_zfac_uv/t/q`, `k_zfac_uv/t/q`, `if_ramping`, `dtramp_min` | any (per domain but `if_ramping`, `dtramp_min`); `guv`, `gt`, `gq` >= 0 |
| `grid_sfdda` | 0, 1 (surface analysis nudging toward the 10-m wind, 2-m potential temperature and 2-m mixing ratio analyses of `wrfsfdda_d0N`, OBSGRID's surface analysis file, per domain, with `grid_fdda = 1` on that domain; as in WRF it also turns the upper-air nudging off inside the PBL). 2 (FASDAS) is not ported |
| `sgfdda_inname`, `sgfdda_interval_m`, `sgfdda_end_h`, `io_form_sgfdda`, `guv_sfc`, `gt_sfc`, `gq_sfc`, `rinblw` | the file name (WRF's default `sgfdda_d<domain>`; OBSGRID writes `wrfsfdda_d<domain>`), minutes between the analyses (> 0, a multiple of the domain's time step), the end of the surface nudging in hours, 2; the coefficients (per domain) and the radius of influence of the observation density weight in km (> 0; -1 on a nest: domain 1's). WRF stops with `sgfdda_begin_*`, `sgfdda_end_y/d/m/s` or `sgfdda_interval_y/d/h/s`, and so does the translation |
| **&stoch** | |
| `skebs` (`stoch_force_opt`), `sppt`, `rand_perturb`, `spp` (`spp_conv`, `spp_pbl`, `spp_lsm`) | 0, 1 on a single real-data domain with column physics, FP32 builds only (WRF's -r8 build has no valid patterns: it passes real(8) arrays to FFTPACK5's real(kind=4) cfft1i / cfft1b); not with tiles, MPI ranks or the adaptive time step; `spp_pbl` not with MYNN (`bl_pbl_physics` / `sf_sfclay_physics` 5) or `gwd_opt = 3`, `spp_lsm` not with RUC. A run resumes from its wrfrst file (not from CPPWRF's own restart file). INI section `[stoch]`, WRF's names |
| `nens`, `iseed_*`, `skebs_vertstruc`, `sppt_vertstruc`, `rand_pert_vertstruc`, `vertstruc_spp_*` (0, 1), `tot_backscat_psi/t`, `ztau_psi/t`, `rexponent_psi/t`, `kminforct`, `lminforct`, `kmaxforct`, `lmaxforct` (SKEBS only, as WRF's check), `gridpt_stddev_*`, `stddev_cutoff_*`, `lengthscale_*`, `timescale_*` | any |
| `obs_nudge_opt` | 0, 1 (observation nudging of wind, temperature and moisture toward `OBS_DOMAIN<id>01` in the case directory (`fdda.obs_file` names another file; WRF's OBSGRID / little_r format), per domain; real-data runs with column physics on a Lambert conformal grid, one process without tiles or MPI ranks, not with the adaptive time step) |
| `obs_nudge_wind/temp/mois`, `obs_coef_wind/temp/mois`, `obs_rinxy`, `obs_twindo`, `obs_ionf`, `obs_prt_freq`, `obs_no_pbl_nudge_uv/t/q`, `fdda_end` | per domain; the switches 0 or 1, `obs_ionf` >= 1; a nest's `obs_twindo` 0 is domain 1's window |
| `max_obs`, `obs_idynin`, `obs_dtramp`, `obs_sfc_scheme_horiz/vert`, `obs_sfcfact`, `obs_sfcfacr`, `obs_dpsmx`, `obs_max_sndng_gap`, `obs_nudgezfullr1/2/4_uv/t/q`, `obs_nudgezrampr1/2/4_uv/t/q`, `obs_nudgezfullmin`, `obs_nudgezrampmin`, `obs_nudgezmax`, `obs_scl_neg_qv_innov` | domain 1's (WRF reads them so); the values on which wrf.exe stops (`max_obs` <= 0, `obs_dpsmx` > 10, inconsistent `obs_nudgez*`) and `obs_idynin` 1 with `obs_dtramp` 0 are errors; `obs_nudge_pstr` must be 0 (WRF 4.8 does not use it); the printout options (`obs_ipf_*`, `obs_npfi`, `obs_prt_max`) change nothing. A run with observation nudging resumes from a WRF `wrfrst` file (the observations are read again from the restart time, as wrf.exe does), not from CPPWRF's native restart file |
| **&domains** | |
| `time_step`, `time_step_fract_num/den` | any stable step |
| `max_dom`, `e_we`, `e_sn`, `e_vert`, `dx`, `dy`, `parent_id`, `i_parent_start`, `j_parent_start`, `parent_grid_ratio`, `parent_time_step_ratio` | static nests (section 6) |
| `feedback`, `smooth_option` | 0, 1; 0, 1, 2 |
| `use_adaptive_time_step`, `target_cfl`, `target_hcfl`, `max_step_increase_pct`, `starting_time_step`, `max_time_step`, `min_time_step` (and `_den`), `step_to_output_time` | real-data runs without `sst_update`: one domain, or two domains with two-way feedback and `adaptation_domain = 1` (the nest's step divides its parent's; per-domain values in [d02] `time_<key>`), in one patch |
| `p_top_requested`, `eta_levels`, `auto_levels_opt`, `dzbot`, `dzstretch_*`, `num_metgrid_*` | real.exe / cppwrf_real |
| **&dynamics** | |
| `rk_ord` | 3 |
| `non_hydrostatic`, `use_theta_m` | `.true.`, 1 |
| `diff_opt`, `km_opt` | 0, 1, 2; 1 (constant K), 2 (1.5-order TKE), 3 (3-D Smagorinsky), 4 (2-D Smagorinsky), 5 (SMS-3DTKE: diff_opt 2, bl_pbl_physics 0, sf_sfclay_physics 1 or 5, one real-data domain) |
| `khdif`, `kvdif`, `c_s`, `c_k`, `mix_isotropic`, `mix_upper_bound`, `mix_full_fields`, `tke_drag_coefficient`, `tke_heat_flux`, `tke_upper_bound`, `*_mix2_off`, `*_mix6_off` | any |
| `diff_6th_opt`, `diff_6th_factor` | 0, 1, 2 |
| `damp_opt`, `zdamp`, `dampcoef`, `w_damping`, `w_crit_cfl` | 0-3; any; 0, 1 |
| `zadvect_implicit` | 0, 1 (implicit-explicit vertical advection, IEVA, on the last RK stage: one real-data domain without nests, run as one patch; any value > 0 is 1 as in WRF) |
| `h_mom_adv_order` = `h_sca_adv_order`, `v_mom_adv_order` = `v_sca_adv_order` | 5, 6; 3, 4 |
| `moist_adv_opt`, `scalar_adv_opt`, `tke_adv_opt` | 0, 1, 2 (monotonic: h 5 / v 3 orders), 3 (WENO), 4 (positive-definite WENO) |
| `momentum_adv_opt` | 1, 3 (WENO) |
| `hybrid_opt`, `etac` | 0, 2 (real.exe makes the coordinate) |
| `hypsometric_opt` | 1, 2 (ideal cases reset to 1, as WRF's `input_wrf` does) |
| `epssm`, `smdiv`, `emdiv`, `time_step_sound`, `top_lid`, `base_temp`, `iso_temp` | any |
| `gwd_opt` | 0, 1 (GWDO; the same on every domain where it is on), 3 (NOAA/GSL drag: one domain, with `bl_pbl_physics` 1) |
| `gwd_diags` | 0, 1 (`gwd_opt` 3: the drag's parts DTAUX3D_LS ... DVSFCG_FD in wrfout and wrfrst) |
| **&bdy_control** | |
| `specified`, `spec_bdy_width`, `spec_zone`, `relax_zone` | real-data domain 1 (`spec_zone` 1, `relax_zone` = `spec_bdy_width` - 1) |
| `periodic_x/y`, `open_xs/xe/ys/ye`, `symmetric_xs/xe/ys/ye` | ideal cases (symmetric: no wind across the walls) |
| **&physics** | |
| `physics_suite` | `'CONUS'`, `'tropical'` and their `-1` entries |
| `mp_physics` | 0, 1 (Kessler), 2 (Purdue Lin: real data, `do_radar_ref = 0`, `progn = 0`), 3 (WSM3) and 4 (WSM5: real data, `do_radar_ref = 0`), 6 (WSM6; `hail_opt` 0, 1), 8 (Thompson), 10 (Morrison two-moment: real data, `morr_rimed_ice` 0 / 1, `progn = 0`, `do_radar_ref = 0`), 14 / 16 (WDM5 / WDM6, double-moment warm rain with the CCN number: real data, one domain or two-way nests, `do_radar_ref = 0`, `ccn_conc`; WDM6 `hail_opt` 0 / 1 and with the column physics), 28 (aerosol-aware Thompson: `aer_init_opt` 0, `wif_input_opt` 0 / 1, not with MYNN), 50 / 51 (P3, one ice category; 51 predicts the droplet number: real data, `do_radar_ref = 0`, `p3_lookupTable_1.dat-v5.4_2momI` in the run directory), 18 (NSSL 2-moment with hail, CCN and graupel / hail volume: real data, one domain or two-way nests, every `nssl_*` option at its default; 17 is translated to 18), 5 (Ferrier-Aligo, FER_MP_HIRES: real data, one domain or two-way nests with max_dom = 2, with the column physics, `ETAMPNEW_DATA.expanded_rain` (or WRF's `_DBL` file under that name) in the run directory), 7 (Goddard 4-ice: real data, one domain, FP64 only, with the column physics and RRTMG LW / SW; `use_mp_re` 0 / 1, `do_radar_ref` 0 / 1) |
| `use_mp_re`, `mp_tend_lim`, `do_radar_ref`, `force_read_thompson` | 0, 1; any; 0, 1; `.false.`, `.true.` |
| `cu_physics`, `cudt` | 0, 1 (Kain-Fritsch; `kfeta_trigger` 1, 3), 2 (Betts-Miller-Janjic), 3 (Grell-Freitas-Li; `ishallow` 0, 1, `clos_choice` 0-16), 5 (Grell-3D; `ishallow` 0, 1, `clos_choice` 0-16, `cugd_avedx` 1, 3), 6 (Tiedtke), 11 (multi-scale Kain-Fritsch; `kfeta_trigger` 1, 3, which MSKF ignores; its clouds always in the radiation), 16 (New Tiedtke); per domain |
| `bmj_rad_feedback` | per domain, with BMJ only; with the radiation a microphysics scheme with cloud water and ice |
| `cu_rad_feedback`, `shallowcu_forced_ra`, `convtrans_avglen_m` | per domain (KF and GF clouds in RRTMG) |
| `bl_pbl_physics`, `bldt` | 0, 1 (YSU; `ysu_topdown_pblmix` 0, 1), 2 (MYJ), 5 (MYNN-EDMF, below; a microphysics with qc, qi and qs: `mp_physics` 4, 6, 8, 10, 14, 16, 17, 18), 7 (ACM2, over the surface layer 1 or 7; a microphysics with qc and qi: `mp_physics` 4, 6, 8, 10, 14, 16, 17, 18, 28, 50, 51), 8 (BouLac, over the surface layer 1 or 2), 4 (QNSE, with the surface layer 4; `mfshconv` 0, 1 (the EDKF mass flux, WRF's default)), 11 (Shin-Hong, with the surface layer 1; one domain; `shinhong_nonlocal_flux`, `shinhong_scu_mixing` (not both `.true.`), `shinhong_ke_dissipation`; `shinhong_tke_diag` is not read by WRF); per domain: a nest's `bl_pbl_physics` is domain 1's or 0 (an LES nest, vertical mixing by `diff_opt` 2 and the nest's `km_opt`; not under MYNN or EEPS, not with `sf_sfclay_physics` 2 or 4, not on a moving nest), `bldt` per domain |
| `bl_mynn_*`, `tke_budget`, `icloud_bl` | `tkeadvect`, `cloudpdf` -2..2, `mixlength` 0..2, `closure` 2.5 / 2.6 / 3.0, `edmf` 0 / 1, `edmf_mom`, `edmf_tke`, `cloudmix`, `mixqt`, `ess`, `mixscalars`, `output` 0 / 1, `tke_budget` 0 / 1, `icloud_bl` 0 / 1 (with MYNN a value above 1 acts as 1, as in WRF; refused with other PBLs) |
| `sf_sfclay_physics` | 0, 1 (revised MM5; `isfflx` 0, 1, `isftcflx` 0-2, `iz0tlnd` 0-2, `kim_tofd`, `tofd_factor`), 2 (Eta), 4 (QNSE, with the QNSE PBL; `fractional_seaice` 0, `isfflx` 1), 5 (MYNN; `sf_mynn_sfcflux_land` 0-3, `sf_mynn_sfcflux_water` 0-4), 7 (Pleim-Xiu, with ACM2 over Noah or the Pleim-Xiu LSM, `fractional_seaice` 0, `isfflx` 1) |
| `grav_settling` | 0, 1, 2 |
| `sf_surface_physics`, `num_soil_layers` | 0 (not with a surface layer or PBL scheme: CPPWRF's column physics runs over a land surface model), 1 (5-layer thermal diffusion, 5 layers; `ifsnow`), 2 (Noah, 4 layers; `opt_thcnd` 1, 2), 3 (RUC, 6 or 9 levels: real data from WRF's real.exe, one domain or two-way nests (FP64 and FP32) with nine levels and revised MM5, `sf_sfclay_physics` 1 or 2 on one domain, a microphysics with cloud water, USGS or MODIS land use), 4 (Noah-MP v5.1.2 with the `&noah_mp` values of the `[phys]` table below, including two-way nests in FP64 and in FP32 with crop and irrigation off), 7 (Pleim-Xiu, 2 layers: real data from WRF's real.exe, one domain, with `sf_sfclay_physics = 7` and ACM2; `pxlsm_smois_init` 0, 1, `pxlsm_modis_veg` 0, 1, `pxlsm_soil_nudge` 0; `num_land_cat` 20, 21, 61 (MODIS), 24, 28 (USGS), 40, 50 (NLCD), `num_soil_cat` 16); `num_soil_layers` is set from `sf_surface_physics` as WRF's check_a_mundo does (another namelist value: a translator note) |
| `sf_urban_physics`, `use_wudapt_lcz` | 0, 1 (single-layer urban canopy model with Noah, one domain with `use_wudapt_lcz` 0 or 1, or two-way nests with `use_wudapt_lcz = 0` and the same urban scheme on every domain, FP64 and FP32 (FP32 checked at night only, including `use_wudapt_lcz = 1` on one domain in U4L, [FP32_IDENTITY.md](FP32_IDENTITY.md)), restarts with `use_wudapt_lcz = 0` (WRF's restart path of urban_var_init; suite cases U4R, UCN3R), not on moving nests; URBPARM.TBL / URBPARM_LCZ.TBL with their default options in the run directory), 2 (BEP, the multi-layer urban canopy model, with Noah and the YSU or BouLac PBL on one domain, `use_wudapt_lcz = 0`, FP64 and FP32 (BouLac: FP64); URBPARM.TBL in the run directory), 3 (BEP+BEM, BEP with the building energy model, with Noah and the YSU PBL on one domain, `use_wudapt_lcz = 0`, FP64 and FP32, without green roofs and roof photovoltaic panels; URBPARM.TBL in the run directory); 0, 1 |
| `sf_lake_physics`, `use_lakedepth`, `lakedepth_default`, `lake_min_elev` | 0, 1 (CLM lake model with Noah or Noah-MP, one real-data domain or two-way nests with the same lake options on every domain (FP64, and FP32 with Noah), not on moving nests, fixed time step; verified against WRF: the suite cases LK1, LK2, LK3, LKV, LKN, restart_lk1, LKN3, LKN3R and LKN3M; in FP32 LK1, LK2, LKIN, LKINO, LKN3, LKN3R and LKN3M, [STATUS.md](STATUS.md)); 0, 1 (use 0. With lake physics active, FP32 refuses the default 1 without `cppwrf.allow_unverified`. The model refuses 1 with LAKE_DEPTH_FLAG = 1 even with the override); any; any (used only with LAKEFLAG = 0 input, which the model stops on) |
| `sf_ocean_physics`, `oml_hml0`, `oml_gamma`, `oml_relaxation_time` | 0, 1 (1-D ocean mixed layer at the water points, module_sf_oml.F, with `sf_sfclay_physics = 1` and Noah or Noah-MP, one real-data domain, tiles (MPI ranks share the patch code, not run in the suite) or two-way nests (FP64, `oml_hml0` > 0), fixed time step, not with the lake model, `sst_update`, `sst_skin` or `fractional_seaice = 1`; verified against WRF: the suite cases OML1, OML2, OML3, OML4, OMLV, OMLNM, OMLN3 and restart_oml1, in FP32 OML1 and OML2, [STATUS.md](STATUS.md)), 2 (3-D PWP ocean, see `omdt`); any (> 0: that depth, 0: H0ML of the input, < 0: H0ML and TMOML of the input); any; any (<= 0: no relaxation) |
| `omdt`, `ocean_levels` | the 3-D PWP ocean (`sf_ocean_physics = 2`, module_sf_3dpwp.F: omlinit, then DPWP at the first step and every `omdt` minutes after the land surface model) with `sf_sfclay_physics = 1` and Noah (Noah-MP is refused) on one real-data domain, without tiles / MPI ranks, fixed time step; the wrfinput must hold the OM_\* fields of WRF's real.exe run with `sf_ocean_physics = 2` (`ocean_z` / `ocean_t` / `ocean_s` are real.exe's); verified against WRF: the suite cases PWP1, PWP2, PWPV and restart_pwp1, in FP32 PWP1 and PWP2, [STATUS.md](STATUS.md); > 0 (minutes; 1 by default); >= 2 (the input's OM_\* levels; 30 by default) |
| `rdmaxalb`, `usemonalb`, `rdlai2d`, `fractional_seaice`, `sst_update` | any; any; Noah; 0, 1; 0, 1 |
| `sst_skin`, `tmn_update`, `lagday` | 0, 1 (skin SST over water, module_sf_sstskin.F); 0, 1 (TMN from the daily mean TSK, module_sf_tmnupdate.F); with `tmn_update = 1` any number of days but 1 (WRF stops there); one value for all domains, Noah (`sf_surface_physics = 2`) only |
| `ra_lw_physics`, `ra_sw_physics`, `radt` | 0, 1 (RRTM LW / Dudhia SW, paired with each other or with RRTMG), 4 (RRTMG) |
| `icloud`, `cldovrlp`, `idcor`, `o3input`, `ghg_input`, `aer_opt`, `swrad_scat` | 0, 1, 2, 3 (MSKF resets `icloud` to 1; 2 and 3 with RRTMG LW and SW on one domain, not with `cu_rad_feedback`, `bmj_rad_feedback`, `icloud_bl = 1` or `mp_physics = 5`); 0-5; 0, 1 (values other than 1 use 0); 0, 2 (resets to 0 without RRTMG); 0, 1 (values other than 1 use 0); 0-3 (1: the Tegen climatology `aerosol*.formatted`; 1-3 in the RRTMG shortwave, one domain, fixed time step; 3 with `mp_physics = 28`, verified in FP64 only: the FP32 builds refuse it without `cppwrf.allow_unverified`); any |
| `topo_wind`, `slope_rad`, `topo_shading`, `shadlen` | 0, 1, 2 (YSU's wind correction; 1 needs VAR_SSO in wrfinput, GOT_VAR_SSO = 1); 0, 1 (with a LW scheme); 0, 1; any > 0: real data, one domain, fixed time step (all four also on two-way nests in FP64, the same values on every domain); `topo_shading` not with tiles or MPI ranks |
| `bucket_mm`, `bucket_J`, `prec_acc_dt` | any (with column physics; `prec_acc_dt` per domain) |

### Suite checks per option

<!-- BEGIN generated by tools/claims.py from data/claims.tsv: do not edit by hand -->

| Component | Claim | Options | Builds | Restarted | Nests | Tiles |
|---|---|---|---|---|---|---|
| Dynamics | adaptive time step | `time.adaptive=true` | D G S I | D G | D G S I | - |
| Dynamics | adaptive time step on a two-way nest (ADN3, ADN3B, ADN3R) | `time.adaptive=true` | D G | D G | D G | - |
| Dynamics | adaptive time step on a two-way nest in FP32 (ADN3, ADS) | `time.adaptive=true` | S I | - | S I | - |
| Dynamics | hybrid_opt 0 | `dyn.hybrid_opt=0` | D G S I F | - | - | D G S I |
| Dynamics | hybrid_opt 2 | `dyn.hybrid_opt=2` | D G S I F | D G | D G S I F | D G |
| Dynamics | hypsometric_opt 1 | `dyn.hypsometric_opt=1` | D G S I | - | - | - |
| Dynamics | periodic lateral boundaries | `domain.bc_x=periodic` | D G S I | - | - | D G S I |
| Dynamics | open lateral boundaries | `domain.bc_x=open` | D G S I F | - | - | D G |
| Dynamics | symmetric lateral boundaries | `domain.bc_x=symmetric` | D G | - | - | - |
| Dynamics | w_damping 1 | `dyn.w_damping=1` | D G S I F | D G S I | D G S I F | D G S I |
| Dynamics | epssm per domain (N3E5: d03 epssm 0.5) | `d03.epssm=0.5` | - | - | D G S I | - |
| Dynamics | damp_opt 1, 2, 3 | `dyn.damp_opt=1,2,3` | D G S I | - | - | - |
| Dynamics | damp_opt 0 in FP32 | `dyn.damp_opt=0` | S I | - | - | - |
| Dynamics | h_adv_order 6 | `dyn.h_adv_order=6` | D G S I | - | - | - |
| Dynamics | v_adv_order 4 | `dyn.v_adv_order=4` | D G S I | - | - | - |
| Dynamics | positive-definite moisture and scalar advection | `dyn.moist_adv_opt=1`, `dyn.scalar_adv_opt=1` | D G S I F | D G S I | D G S I F | D G S I |
| Dynamics | positive-definite advection with h_adv_order 6 | `dyn.moist_adv_opt=1`, `dyn.h_adv_order=6` | D G | - | - | - |
| Dynamics | moist_adv_opt 2, 3, 4 | `dyn.moist_adv_opt=2,3,4` | D G S I | - | - | - |
| Dynamics | scalar_adv_opt 2, 3 | `dyn.scalar_adv_opt=2,3` | D G S I | - | - | - |
| Dynamics | scalar_adv_opt 4 in FP32 (TSA4: Thompson's scalars) | `dyn.scalar_adv_opt=4` | S I | - | - | - |
| Dynamics | moist_adv_opt 0 in FP32 | `dyn.moist_adv_opt=0` | S I | - | - | - |
| Dynamics | scalar_adv_opt 0 in FP32 (TSA0: Thompson's scalars) | `dyn.scalar_adv_opt=0` | S I | - | - | - |
| Dynamics | tke_adv_opt 2, 4 | `dyn.tke_adv_opt=2,4` | D G S I | - | - | - |
| Dynamics | tke_adv_opt 0 in FP32 | `dyn.tke_adv_opt=0` | S I | - | - | - |
| Dynamics | momentum_adv_opt 3 | `dyn.momentum_adv_opt=3` | D G S I F | - | D G | - |
| Diffusion | diff_opt 1 with km_opt 1, 3, 4 | `dyn.diff_opt=1`, `dyn.km_opt=1,3,4` | D G | - | - | - |
| Diffusion | diff_opt 1 with km_opt 1 in FP32 | `dyn.diff_opt=1`, `dyn.km_opt=1` | S I | - | - | - |
| Diffusion | diff_opt 2 with km_opt 2 | `dyn.diff_opt=2`, `dyn.km_opt=2` | D G S I F | D G | - | D G S I |
| Diffusion | diff_opt 2 with km_opt 5 (SMS-3DTKE) | `dyn.diff_opt=2`, `dyn.km_opt=5` | D G S I | D G S I | - | - |
| Diffusion | km_opt 5 with sf_sfclay_physics 1, 5 | `dyn.km_opt=5`, `phys.sf_sfclay_physics=1,5` | D G | - | - | - |
| Diffusion | diff_6th_opt 1, 2 | `dyn.diff_6th_opt=1,2` | D G S I | - | - | - |
| Microphysics | Kessler (1) | `phys.mp_physics=1` | D G S I F | - | - | D G S I |
| Microphysics | WSM6 (6) | `phys.mp_physics=6` | D G S I F | D G S I | D G S I | D G S I |
| Microphysics | Thompson (8) | `phys.mp_physics=8` | D G S I F | D G S I | D G S I | D G S I |
| Microphysics | Morrison (10) | `phys.mp_physics=10` | D G S I F | D G | D G | D G |
| Microphysics | Morrison morr_rimed_ice 0 | `phys.mp_physics=10`, `phys.morr_rimed_ice=0` | D G S I | - | - | - |
| Microphysics | aerosol-aware Thompson (28) | `phys.mp_physics=28` | D G S I | D G S I | D G S I | - |
| Microphysics | P3 (50) | `phys.mp_physics=50` | D G S I F | D G S I | D G S I | - |
| Microphysics | P3 (51) | `phys.mp_physics=51` | D G | - | D G | - |
| Microphysics | NSSL (18) | `phys.mp_physics=18` | D G S I F | D G S I | D G S I | - |
| Microphysics | NSSL (17: WRF's namelist value) | - | D G | - | - | - |
| Microphysics | aerosol-aware Thompson with wif_input_opt 1 (real.exe's mp_physics 28 inputs) | `phys.mp_physics=28`, `phys.wif_input_opt=1` | D G S I | D G S I | D G S I | - |
| Microphysics | Purdue Lin (2) | `phys.mp_physics=2` | D G S I F | D G S I | D G S I | - |
| Microphysics | WSM3 (3), WSM5 (4) | `phys.mp_physics=3,4` | D G S I F | D | - | - |
| Microphysics | WDM6 (16) | `phys.mp_physics=16` | D G S I F | D G S I | D G S I | - |
| Microphysics | WDM6 hail_opt 1 | `phys.mp_physics=16`, `phys.hail_opt=1` | D G F | - | D G | - |
| Microphysics | WDM5 (14) | `phys.mp_physics=14` | D G S I F | - | D G S I | - |
| Microphysics | Ferrier-Aligo (5) | `phys.mp_physics=5` | D G S I | D G S I | D G S I | D G |
| Microphysics | Goddard 4-ice (7) | `phys.mp_physics=7` | D G | D G | - | D G |
| Microphysics | Goddard use_mp_re 0 | `phys.mp_physics=7`, `phys.use_mp_re=0` | D G | D G | - | - |
| Microphysics | Goddard do_radar_ref 1 | `phys.mp_physics=7`, `phys.do_radar_ref=1` | D G | D G | - | - |
| Cumulus | Kain-Fritsch (1) | `phys.cu_physics=1` | D G S I F | D G S I | D G S I | D G S I |
| Cumulus | multi-scale Kain-Fritsch (11) | `phys.cu_physics=11` | D G S I F | D | D G | - |
| Cumulus | Grell-Freitas-Li (3) | `phys.cu_physics=3` | D G S I F | D G | D G | D G |
| Cumulus | Tiedtke (6) | `phys.cu_physics=6` | D G S I | D S I | D G | D G S I |
| Cumulus | New Tiedtke (16) | `phys.cu_physics=16` | D G S I F | D G | D G | - |
| Cumulus | Betts-Miller-Janjic (2) | `phys.cu_physics=2` | D G S I F | D G | - | - |
| Cumulus | bmj_rad_feedback | `phys.cu_physics=2`, `phys.bmj_rad_feedback=true` | D G S I | - | - | - |
| Cumulus | Grell-3D (5) | `phys.cu_physics=5` | D G S I F | D | D G | - |
| Cumulus | Grell-3D ishallow 0, 1 | `phys.cu_physics=5`, `phys.ishallow=0,1` | D G | - | - | - |
| Cumulus | Grell-3D cugd_avedx 3 | `phys.cu_physics=5`, `phys.cugd_avedx=3` | D G S I | - | - | - |
| Cumulus | Grell-3D clos_choice 1, 4, 7, 10 | `phys.cu_physics=5`, `phys.clos_choice=1,4,7,10` | D G | - | - | - |
| Cumulus | Grell-Freitas-Li clos_choice 1, 4, 7, 10 in FP32 | `phys.cu_physics=3`, `phys.clos_choice=1,4,7,10` | S I | - | - | - |
| PBL, surface layer, land surface | YSU (1) | `phys.bl_pbl_physics=1` | D G S I F | D G S I | D G S I | D G S I |
| PBL, surface layer, land surface | MYJ (2) | `phys.bl_pbl_physics=2` | D G S I F | D G S I | D G | D G S I |
| PBL, surface layer, land surface | ACM2 (7) over the surface layer 1, 7 | `phys.bl_pbl_physics=7`, `phys.sf_sfclay_physics=1,7` | D G | D | - | - |
| PBL, surface layer, land surface | MYNN-EDMF (5) | `phys.bl_pbl_physics=5` | D G S I | D G | D | D G |
| PBL, surface layer, land surface | MYNN over the surface layers 1, 2, 5 | `phys.bl_pbl_physics=5`, `phys.sf_sfclay_physics=1,2,5` | D G | D G | - | - |
| PBL, surface layer, land surface | MYNN icloud_bl 0 | `phys.bl_pbl_physics=5`, `phys.icloud_bl=0` | D G S I | - | - | - |
| PBL, surface layer, land surface | bl_mynn_tkeadvect | `phys.bl_mynn_tkeadvect=true` | D G S I | D G | D | D G |
| PBL, surface layer, land surface | bl_mynn_cloudpdf -2, -1, 0, 1 | `phys.bl_mynn_cloudpdf=-2,-1,0,1` | D G S I | - | - | - |
| PBL, surface layer, land surface | bl_mynn_mixlength 0, 2 | `phys.bl_mynn_mixlength=0,2` | D G S I | D G | - | - |
| PBL, surface layer, land surface | bl_mynn_closure 2.5, 3.0 | `phys.bl_mynn_closure=2.5,3` | D G S I | D G | - | - |
| PBL, surface layer, land surface | bl_mynn_edmf 0 | `phys.bl_mynn_edmf=0` | D G S I | D G | - | - |
| PBL, surface layer, land surface | bl_mynn_edmf_tke 1 | `phys.bl_mynn_edmf_tke=1` | D G S I | D G | - | D G |
| PBL, surface layer, land surface | bl_mynn_cloudmix 0 | `phys.bl_mynn_cloudmix=0` | D G S I | D G | - | - |
| PBL, surface layer, land surface | bl_mynn_mixqt 1 | `phys.bl_mynn_mixqt=1` | D G S I | D G | - | D G |
| PBL, surface layer, land surface | bl_mynn_ess 0 | `phys.bl_mynn_ess=0` | D G S I | D G | - | - |
| PBL, surface layer, land surface | bl_mynn_output 1 | `phys.bl_mynn_output=1` | D G S I | D G | - | D G |
| PBL, surface layer, land surface | tke_budget 1 | `phys.tke_budget=1` | D G S I | D G | - | D G |
| PBL, surface layer, land surface | MYNN WRF defaults (MYNN, MYNNSF1, MYNNSF2) | - | D G | D G | - | - |
| PBL, surface layer, land surface | MYNN WRF defaults in FP32 (MYNN) | - | S I | - | - | - |
| PBL, surface layer, land surface | sf_mynn_sfcflux_land 1, 2, 3 | `phys.sf_mynn_sfcflux_land=1,2,3` | D G S I | - | - | - |
| PBL, surface layer, land surface | sf_mynn_sfcflux_water 0, 2, 3, 4 | `phys.sf_mynn_sfcflux_water=0,2,3,4` | D G S I | - | - | - |
| PBL, surface layer, land surface | grav_settling 1, 2 | `phys.grav_settling=1,2` | D G S I | D G | - | - |
| PBL, surface layer, land surface | revised MM5 (1), Eta (2), MYNN (5), Pleim-Xiu (7) surface layers | `phys.sf_sfclay_physics=1,2,5,7` | D G S I | D G | D | D G |
| PBL, surface layer, land surface | 5-layer thermal diffusion (1) | `phys.sf_surface_physics=1` | D G S I | D G | - | - |
| PBL, surface layer, land surface | Noah (2) | `phys.sf_surface_physics=2` | D G S I F | D G S I | D G S I | D G S I |
| PBL, surface layer, land surface | usemonalb, rdlai2d | `phys.usemonalb=true`, `phys.rdlai2d=true` | D G S I | D G | - | - |
| PBL, surface layer, land surface | Noah-MP (4) | `phys.sf_surface_physics=4` | D G S I F | D G S I | D G S I | - |
| PBL, surface layer, land surface | Noah-MP dveg 1-3, 5-9 | `phys.dveg=1,2,3,5,6,7,8,9` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_runsrf 1, 2, 4, 6, 7 | `phys.opt_runsrf=1,2,4,6,7` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_runsub 1, 2, 4 | `phys.opt_runsub=1,2,4` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_crs 2, opt_btr 2 | `phys.opt_crs=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_btr 2, 3 | `phys.opt_btr=2,3` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_sfc 2 | `phys.opt_sfc=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_frz 2 | `phys.opt_frz=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_inf 2 | `phys.opt_inf=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_rad 1, 2 | `phys.opt_rad=1,2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_alb 1 | `phys.opt_alb=1` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_snf 2-5 | `phys.opt_snf=2,3,4,5` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_tbot 1 | `phys.opt_tbot=1` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_stc 2 | `phys.opt_stc=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_stc 3 | `phys.opt_stc=3` | D\* G\* | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_gla 2 | `phys.opt_gla=2` | D\* G\* | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_rsf 2-4 | `phys.opt_rsf=2,3,4` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_tksno 2-5 | `phys.opt_tksno=2,3,4,5` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_compact 1 | `phys.opt_compact=1` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_scf 2 | `phys.opt_scf=2` | D\* G\* S I | - | - | - |
| PBL, surface layer, land surface | Noah-MP opt_wetland 1 | `phys.opt_wetland=1` | D G S I | D | - | - |
| PBL, surface layer, land surface | Noah-MP soiltstep | `phys.soiltstep=180` | D\* G\* S I | D\* | - | - |
| PBL, surface layer, land surface | fractional_seaice 1 | `phys.fractional_seaice=1` | D G S I | D S I | D G | D G S I |
| PBL, surface layer, land surface | sst_update 1 | `phys.sst_update=1` | D G S I | - | - | - |
| PBL, surface layer, land surface | sst_skin 1 | `phys.sst_skin=1` | D G S I F | D S I | D G S I | D G |
| PBL, surface layer, land surface | tmn_update 1 | `phys.tmn_update=1` | D G S I F | D S I | D G S I | D G |
| PBL, surface layer, land surface | gwd_opt 1 | `dyn.gwd_opt=1` | D G S I | D S I | D G | D G S I |
| PBL, surface layer, land surface | gwd_opt 3, gwd_diags 0 / 1 | `dyn.gwd_opt=3`, `dyn.gwd_diags=0,1` | D G | - | - | - |
| Land surface | RUC LSM (3) | `phys.sf_surface_physics=3` | D G S I F | D G S I | D G S I | - |
| Land surface | RUC with MYJSFC + MYJ, 6 levels | `phys.sf_surface_physics=3`, `phys.sf_sfclay_physics=2`, `phys.num_soil_layers=6` | D G F | D | - | - |
| Land surface | RUC with 6 levels in FP32 (RUC6, revised MM5 surface layer) | `phys.sf_surface_physics=3`, `phys.num_soil_layers=6` | S I | - | - | - |
| Land surface | RUC on two-way nests (RUCN3, RUCN3R) | `phys.sf_surface_physics=3` | D G S I | D G S I | D G S I | - |
| Land surface | Pleim-Xiu LSM (7) | `phys.sf_surface_physics=7` | D G S I | D G | - | D G |
| Land surface | pxlsm_modis_veg 1 | `phys.sf_surface_physics=7`, `phys.pxlsm_modis_veg=1` | D G S I | D | - | - |
| PBL | BouLac (8) | `phys.bl_pbl_physics=8` | D G S I F | D | - | - |
| PBL | BouLac over the surface layer 1, 2 | `phys.bl_pbl_physics=8`, `phys.sf_sfclay_physics=1,2` | D G | - | - | - |
| PBL | BouLac with BEP | `phys.bl_pbl_physics=8`, `phys.sf_urban_physics=2` | D G | - | - | - |
| PBL | Shin-Hong (11) | `phys.bl_pbl_physics=11` | D G S I | D | - | D G |
| PBL | Shin-Hong options (SHO) | `phys.bl_pbl_physics=11`, `phys.shinhong_scu_mixing=true`, `phys.shinhong_nonlocal_flux=false` | D G S I | - | - | D G |
| PBL and surface layer | QNSE (4) with mfshconv 0, 1 | `phys.bl_pbl_physics=4`, `phys.sf_sfclay_physics=4`, `phys.mfshconv=0,1` | D G F | D | - | - |
| PBL and surface layer | QNSE (4) with its default mfshconv 1 in FP32 (OPJ) | `phys.bl_pbl_physics=4`, `phys.sf_sfclay_physics=4` | S I | - | - | - |
| Radiation | RRTMG LW and SW (4) | `phys.ra_lw_physics=4`, `phys.ra_sw_physics=4` | D G S I F | D G S I | D G S I | D G S I |
| Radiation | RRTM LW (1) with RRTMG SW | `phys.ra_lw_physics=1`, `phys.ra_sw_physics=4` | D G S I | - | - | - |
| Radiation | RRTM LW (1) with Dudhia SW | `phys.ra_lw_physics=1`, `phys.ra_sw_physics=1` | D G | - | - | - |
| Radiation | Dudhia SW (1) with RRTMG LW | `phys.ra_sw_physics=1`, `phys.ra_lw_physics=4` | D G S I F | - | - | - |
| Radiation | swrad_scat | `phys.swrad_scat=1.5` | D G S I | - | - | - |
| Radiation | cldovrlp 0, 1, 3, 4, 5 | `phys.cldovrlp=0,1,3,4,5` | D G S I | - | - | - |
| Radiation | cldovrlp 0, 4 in FP32 | `phys.cldovrlp=0,4` | S I | - | - | - |
| Radiation | cu_rad_feedback with Kain-Fritsch, Grell-Freitas | `phys.cu_rad_feedback=true`, `phys.cu_physics=1,3` | D G | D G | - | - |
| Radiation | icloud 0, 2, 3 | `phys.icloud=0,2,3` | D G S I | - | - | - |
| Radiation | swint_opt 1 | `phys.swint_opt=1` | D G S I | D | - | - |
| Radiation | aer_opt 1 | `phys.aer_opt=1` | D G S I | D | - | - |
| Radiation | aer_opt 2 | `phys.aer_opt=2` | D G S I | D | - | - |
| Radiation | aer_opt 2 with aer_type 3 and the options 3 (AER2S) | `phys.aer_opt=2`, `phys.aer_type=3` | D G S I | D | - | - |
| Radiation | aer_opt 3 with mp_physics 28 | `phys.aer_opt=3`, `phys.mp_physics=28` | D G | D | - | - |
| Radiation | RRTM LW (1) with RRTMG SW in FP32 (RRTMP4) | `phys.ra_lw_physics=1`, `phys.ra_sw_physics=4` | S I | - | - | - |
| Terrain options | topo_wind 1, 2 | `phys.topo_wind=1,2` | D G S I | D | D G | - |
| Terrain options | slope_rad 1 | `phys.slope_rad=1` | D G S I F | D G | D G | D G |
| Terrain options | topo_shading 1 | `phys.topo_shading=1` | D G S I F | D G | D G | - |
| Urban canopy | single-layer UCM (1) | `phys.sf_urban_physics=1` | D G S I F | D G S I | D G S I | - |
| Urban canopy | UCM use_wudapt_lcz 1 | `phys.sf_urban_physics=1`, `phys.use_wudapt_lcz=1` | D G S I | - | - | - |
| Urban canopy | UCM restarts from WRF's wrfrst (U4R, UCN3R) | - | D G S I | D G S I | D G S I | - |
| Urban canopy | BEP (2) with YSU | `phys.sf_urban_physics=2`, `phys.bl_pbl_physics=1` | D G S I | D G S I | - | - |
| Urban canopy | BEP+BEM (3) | `phys.sf_urban_physics=3` | D G S I | D G S I | - | - |
| Lake model | CLM lake (1) | `phys.sf_lake_physics=1` | D G S I F | D G S I | D G S I | - |
| Lake model | lake with Noah-MP | `phys.sf_lake_physics=1`, `phys.sf_surface_physics=4` | D G | - | - | - |
| Lake model | use_lakedepth 0, lakedepth_default | `phys.sf_lake_physics=1`, `phys.lakedepth_default=0` | D G | - | - | - |
| Lake model | lakedepth_default 10 in FP32 (LK2) | `phys.sf_lake_physics=1`, `phys.lakedepth_default=10` | S I | - | - | - |
| Ocean mixed layer | ocean mixed layer (1) | `phys.sf_ocean_physics=1` | D G S I | D G S I | D G | D G |
| Ocean mixed layer | oml_hml0 > 0, 0, < 0 | `phys.sf_ocean_physics=1`, `phys.oml_hml0=20,0,-1` | D G | - | - | - |
| Ocean mixed layer | OML with isftcflx 1, 2 | `phys.sf_ocean_physics=1`, `phys.isftcflx=1,2` | D G | - | - | - |
| Ocean mixed layer | oml_hml0 > 0 with isftcflx 1, oml_gamma, oml_relaxation_time in FP32 (OML2) | `phys.sf_ocean_physics=1`, `phys.oml_hml0=20`, `phys.isftcflx=1` | S I | - | - | - |
| Ocean mixed layer | OML with Noah-MP | `phys.sf_ocean_physics=1`, `phys.sf_surface_physics=4` | D G | - | - | - |
| 3-D PWP ocean | 3-D PWP ocean (2) | `phys.sf_ocean_physics=2` | D G S I | D G S I | - | - |
| 3-D PWP ocean | PWP omdt 3, 20 levels | `phys.sf_ocean_physics=2`, `phys.omdt=3`, `phys.ocean_levels=20` | D G S I | - | - | - |
| 3-D PWP ocean | PWP isftcflx 1 | `phys.sf_ocean_physics=2`, `phys.isftcflx=1` | D G S I | - | - | - |
| Nudging | grid nudging (grid_fdda 1) | `fdda.grid_fdda=1` | D G S I F | - | D G | D G |
| Nudging | spectral nudging (SN4A-C, SN5A-C) | - | S I | - | - | - |
| Nudging | surface analysis nudging (grid_sfdda 1) | `fdda.grid_sfdda=1` | D G | D | D G | - |
| Nudging | grid nudging fgdt, fgdtzero, if_ramping with dtramp_min < 0 in FP32 (FDX, FDY against WRF real\*4, drop-in) | - | S I | - | - | - |
| Nudging | surface analysis nudging in FP32 (SF1 against WRF real\*4, drop-in) | - | S I | - | - | - |
| Nudging | observation nudging (obs_nudge_opt 1) | `fdda.obs_nudge_opt=1` | D G S I F | D | D G S I | - |
| Nesting | two domains (max_dom 2) | `domains.max_dom=2` | D G S I F | D G S I | D G S I F | D G S I |
| Nesting | one-way nests (feedback 0) | `domains.feedback=0` | D G S I F | - | D G S I F | - |
| Nesting | smooth_option 0, 1, 2 | `domains.smooth_option=0,1,2` | D G | - | D G | - |
| Nesting | three domains | `domains.max_dom=3` | D G S I | D G S I | D G S I | - |
| Nesting | Noah-MP on two-way nests (NMPN3, NMPN3R) | `phys.sf_surface_physics=4` | D G S I | D G S I | D G S I | - |
| Nesting | nests from input stream 2 (FIS3) | - | D G S I | D | D G S I | - |
| Nesting | offline one-way nesting on cppwrf_ndown's / ndown.exe's files (NDF, NDC) | - | D G S I | - | - | - |
| Moving nests | prescribed moves (MV1, MV2, MNC, MNT) | `domains.num_moves=2,4` | D G | - | D G | - |
| Moving nests | MV1 and MV2 against WRF real\*4 | `domains.num_moves=2,4` | S I | - | S I | - |
| Vortex-following nests | vortex following (VX1, VX2) | `domains.vortex_following=true` | D G | - | D G | - |
| Vortex-following nests | VX1 and VX2 against WRF real\*4 | `domains.vortex_following=true` | S I | - | S I | - |
| Namelist | physics_suite CONUS / tropical configurations (D0, D0V, CONL, MNC, TROP, MNT) | - | D G | D | D G | D G |
| Initialisation | dfi_opt 2, 3 | `dfi.opt=2,3` | D G | - | - | - |
| Initialisation | restarted after the DFI (DFI3R) | `dfi.opt=3` | D | D | - | - |
| Vertical advection | zadvect_implicit 1 | `dyn.zadvect_implicit=1` | D G S I | D | - | - |
| Vertical advection | drop-in IEV (cppwrf-wrf in WRF's run directory) | - | D | - | - | - |
| Stochastic physics | SKEBS | `stoch.skebs=1` | S I | S I | - | - |
| Stochastic physics | SPPT | `stoch.sppt=1` | S I | S I | - | - |
| Stochastic physics | rand_perturb | `stoch.rand_perturb=1` | S I | S I | - | - |
| Stochastic physics | SPP | `stoch.spp=1` | S I | S I | - | - |
| Stochastic physics | restart (STAR) | - | S I | S I | - | - |
| LES nests | LES nests under a PBL parent | `d02.phys_bl_pbl_physics=0` | D G S I | D G S I | D G S I | - |
| Diagnostics | buckets bucket_mm, bucket_J | `phys.bucket_mm=0.05` | D G | - | - | - |
| Diagnostics | prec_acc_dt | `phys.prec_acc_dt=2` | D G | - | - | - |
| Diagnostics | buckets in FP32 (OPB) | `phys.bucket_mm=0.5`, `phys.bucket_j=1e6` | S I | - | - | - |
| Diagnostics | prec_acc_dt in FP32 (OPB) | `phys.prec_acc_dt=30` | S I | - | - | - |
| Diagnostics | output_diagnostics 1 | `phys.output_diagnostics=1` | D G S I | D | - | - |
| Diagnostics | do_radar_ref 1 | `phys.do_radar_ref=1` | D G S I | D G | D G | D G |
| Diagnostics | nwp_diagnostics 1 | `phys.nwp_diagnostics=1` | D G S I | D G | D G | D G |
| Diagnostics | p_lev_diags 1 | `diags.p_lev_diags=1` | D G S I | D G | D G | - |
| Diagnostics | z_lev_diags 1 | `diags.z_lev_diags=1` | D G S I | D G | D G | - |
| Lightning | lightning_option 1, 2, 3, 11 | `phys.lightning_option=1,2,3,11` | D G S I | - | - | - |
| Lightning | lightning_option 2 restarted (LTN2) | `phys.lightning_option=2` | D G | D | - | - |
| I/O | the restart checks (`restart_<case>`: CPPWRF's own restart file; WRF's wrfrst where WRF's resumed run exists) | - | D G | D G | - | - |
| I/O | cppwrf_real (cppwrf-run from met_em files) | - | D G | - | - | - |
| Domain decomposition | tiles (run.tiles) | `run.tiles!=1x1` | D G S I | D S I | D G S I | D G S I |
| Ideal cases | WRF ideal.exe cases | - | D G S I F | - | - | D G S I |
| Ideal cases | em_quarter_ss, em_squall2d_x / y, em_grav2d_x, em_hill2d_x in FP32 (WRF real\*4 ideal.exe) | `run.case=em_quarter_ss,em_squall2d_x,em_squall2d_y,em_grav2d_x,em_hill2d_x` | S I | - | - | - |

Suite checks: the builds in which suite cases (tests/verify/cases) run the claim, generated from data/claims.tsv and checked by `tools/claims.py --check` in every CI run (a claim without a case fails): D CPU FP64, G CUDA FP64 (against WRF real\*8), S CPU FP32, I CUDA FP32 identity (against WRF real\*4), all at tolerance 0; F fast CUDA FP32 (relative L2 tolerances). Restarted, Nests, Tiles: cases of that build that also restart (from WRF's or CPPWRF's restart files), run more than one domain, or run as several tiles. \* (after a letter): backed by slow suite cases only (`suite.slow`, the long runs that `wrf_suite.py --slow` runs on request), which the per-merge CI leaves out. † (after G or I): GPU proof pending: the CUDA cases are defined in the suite, but their GPU run for this version has not passed yet (the CPU checks of the same claim have).

<!-- END generated by tools/claims.py -->

Known limitation (rule: verified = active case + failing mutant): a letter above means that a case runs the value.
Values the suite runs without reaching their code are not verified: in the FP64 builds scalar_adv_opt 4, w_crit_cfl,
target_cfl, target_hcfl, min_time_step, p_lev_missing, vortex_interval, max_vortex_speed, bl_mynn_mixscalars 1,
ifsnow 0, opt_runsub 6 and 7, iccg_method 2, obs_dpsmx, obs_sfcfact, obs_sfc_scheme_vert 1 and obs_nudgezmax (the
rows of [STATUS.md](STATUS.md) say so). FP32 coverage is assessed separately: the FP32 builds refuse the values on
their own `--unproven` lists unless `cppwrf.allow_unverified` is set (below).

### Verified combinations

Each option value above is verified on its own; a run combines several of them. The model also checks the run as a
whole against the combinations the suite compares with WRF: `data/verified_combos.txt`, generated by
`tools/verified_combos.py` from the cases in `tests/verify/cases` (each case's configuration and `--set` list, the
resumed leg of each restarted case, the restart checks), one row per suite run with its build, its composition
features and each domain's physics selectors. The ctest `verified_combos_current` fails when the table is out of date
with the cases, and `combo_cases` checks that the model accepts every suite run of every build.

What is checked:

- **Physics selectors** (one value each per domain): `mp_physics`, `cu_physics`, `bl_pbl_physics`,
  `sf_sfclay_physics`, `sf_surface_physics`, `ra_lw_physics`, `ra_sw_physics`, `sf_urban_physics`,
  `sf_ocean_physics`, `sf_lake_physics`. The other options (diffusion, advection, nudging, diagnostics, scheme
  sub-options such as the Noah-MP or MYNN switches) are checked one value at a time by the translator's tables and the
  verification tiers above, not in combination; the FP32 builds also check them against `data/verified_options.txt`
  by [the rule of "Option values of the FP32 builds"](#option-values-of-the-fp32-builds) below.
- **Composition features**: `nest` (`max_dom > 1`), `moving` (a moving or vortex-following nest), `restart` (resumed
  from a restart file), `decomposed` (more than one patch: `run.tiles` or MPI ranks), `adaptive` (the adaptive time
  step) and `dfi` (the digital filter initialisation).
- **Builds**: CPU FP64, CUDA FP64, CPU FP32, CUDA FP32 identity, and the fast CUDA FP32 build (its tolerance cases and
  the identity build's). A HIP build has no verified combination (no suite case has run on an AMD GPU).

The rule (`src/io/verified_combos.cpp`; `tools/verified_combos.py` is the same in Python). A run is verified when

1. each domain's ten selectors are those of a domain of some suite run, in any build (the schemes have run together);
2. each scheme of the run (a selector's non-zero value) has run in this build, and in this build with each feature of
   the run (for example Thompson nested and restarted on the GPU);
3. the run's features have run together in this build (for example a nested, decomposed, restarted run);
4. a domain with a multi-layer urban scheme (`sf_urban_physics` 2 BEP, 3 BEP+BEM), whose terms and restart fields
   are coupled to the PBL scheme's, has run with its PBL scheme in this build with each feature of the run (BEP with
   BouLac resumed from a restart file is not verified by BEP and BouLac each having been resumed);
5. a nested run with tiles or MPI ranks has the nest layout the suite's decomposed nest cases run: two domains,
   two-way feedback (`feedback = 1`), `smooth_option = 2` (a nest of a nest, siblings, a one-way nest or another
   smoother has run in one patch only).

A run the gate accepts is not itself compared with WRF and need not be one of the suite's runs: the gate accepts a
combination whose parts the suite's cases have covered by these rules. Bit identity at tolerance 0 is the result of
the suite's named comparisons (the cases in [STATUS.md](STATUS.md) and [FP32_IDENTITY.md](FP32_IDENTITY.md)).

Why this granularity. The coupling of the schemes (which fields one writes and the next reads, in what order) is the
same code in every build, so the exact set of schemes is checked once, across builds (rule 1). What a build changes is
each scheme's arithmetic (FP32 must match WRF real\*4 scheme by scheme) and its kernels (CPU or CUDA), and what a
feature adds is per scheme too (its restart fields, its nest interpolation and feedback, its halo exchanges), so
those are checked per scheme and build (rule 2). Checking every scheme set with every feature in every build would
refuse most real configurations the suite has in fact covered piece by piece; checking schemes one at a time only
would accept scheme sets that never ran together. A selector's 0 (off) brings no code, so rule 2 does not ask for it.

Anything else stops at start-up, after the specific refusals of the configuration, with the reasons and the nearest
verified combination, for example:

```
cppwrf: error: this combination is not verified (no suite case compares it with WRF; data/verified_combos.txt):
cuda_sp_id run, features decomposed, physics 10.1.1.1.2.4.4.0.0.0 (mp.cu.pbl.sfclay.lsm.ra_lw.ra_sw.urban.ocean.lake
per domain): mp=10 has not run with feature decomposed in the cuda_sp_id build; the nearest verified combination is
real_morr_fp32_cuda_id (features -, physics 10.1.1.1.2.4.4.0.0.0); set cppwrf.allow_unverified = true
(namelist.input: &cppwrf allow_unverified = .true. /) to run it
```

With `cppwrf.allow_unverified = true` (`&cppwrf allow_unverified = .true. /` in `namelist.input`) the run goes on with
a warning, and every wrfout / wrfrst file carries `combination=<build>:<features>:<physics>:unverified` in its
`CPPWRF_UNVERIFIED_OPTIONS` attribute. A run with the RUC LSM (`sf_surface_physics = 3`) carries
`ruc_thin_snow_ilnb:wrf_undefined` there: for snow thinner than RUC's SNTH, WRF's SFCTMP reads an uninitialised
local (ILNB) for the snow temperature TSNAV and the next step's snow compaction, so WRF's own result is undefined at
those points; CPPWRF starts ILNB at 0 (`src/phys/lsm_ruc/ruc.hpp`). `cppwrf-check` prints the verdict per build (the line `Verified combinations
(...): verified in ...; not in ...`) and exits with status 1 when the combination is verified in no build and
`allow_unverified` is not set; `wrf2cppwrf.py` names the builds in which a translated namelist is not verified (the
build is the model's). `cppwrf-check` counts `restart = .true.` as the resumed run `cppwrf-wrf` makes of it; a resume
given by `--set run.restart_file=...` is known to the model only. `cppwrf --check-combination
<config.ini> [--set ...] [--build B]` prints the verdict of a configuration without running it. A new suite case adds
its rows when the table is regenerated (`python3 tools/verified_combos.py`); a drop-in case (`dropin:` configuration)
names the suite case of the same physics and domains in its group's `DROPIN_LIKE`. The environment variable
`CPPWRF_VERIFIED_COMBOS_EXTRA` (a file of further rows in the table's format) is a test hook: its rows count as
verified, the model prints one warning line naming it, and every wrfout / wrfrst file of such a run carries
`verified_combos_extra` in `CPPWRF_UNVERIFIED_OPTIONS`.

#### Option values of the FP32 builds

The selectors' rule does not see the other options, and an FP64 case does not prove an option's FP32 arithmetic: an
FP32 build must match WRF real\*4 constant by constant and loop by loop. So the FP32 builds (CPU FP32, CUDA FP32
identity, the fast CUDA FP32 build) also check every other option of a run against `data/verified_options.txt`,
generated by `tools/verified_options.py` from the same suite runs and from the model's sources. The FP64 builds are
not checked against this table; their behaviour is unchanged.

The table has

- one `key` row per option: every key the model reads in the sections `[phys]`, `[dyn]`, `[fdda]`, `[stoch]` and
  `[diags]` besides the ten selectors, and `run.case`, `tracers.names`, a nest's `feedback`, `smooth_option`,
  `spec_bdy_width` and `blend_width`, the moving nests' `track_level`, `corral_dist`, `vortex_interval`,
  `max_vortex_speed` and `time_to_move`, and the time step's options (`time.time_step_sound`,
  `time.step_to_output_time`, the adaptive step's limits); with its class and the value the model takes without the
  key, both read from the sources' own readers of the configuration;
- one row per build (`cpu_sp`, `cuda_sp_id`, `cuda_fast`) and option value that a suite run of the build has, with
  the first case that runs it (the CPU FP32 and CUDA FP32 identity cases compare with WRF real\*4 at tolerance 0;
  the deprecated fast CUDA FP32 build's rows come from its relative-L2 tolerance cases);
- one `nodefault` row per build and option whose default no case of the build runs where the option acts:
  `dyn.khdif` with constant K (the FP32 cases with km_opt 1 all set khdif, so its default 0 is refused there, set or
  not), and the options of a scheme or feature whose FP32 cases all set
  them (for example `phys.radt` with radiation: every FP32 radiation case sets `radt`; the observation nudging
  switches `obs_nudge_wind`, `obs_coef_wind` and `obs_rinxy`);
- one `acts` row per option and condition where the option's code runs only with another option: `acts <key>
  <controller>=<its default> <values>` (`!values`: none of them; several controllers joined by `&`:
  `acts <key> <c1>=<d1>&<c2>=<d2> <v1>&<v2>`), for example `acts phys.mfshconv
  phys.bl_pbl_physics=0 4` and `acts phys.radt phys.ra_lw_physics=0 !0` (radt acts with longwave or shortwave
  radiation or `topo_shading`). The conditions are written in `tools/verified_options.py` (`ACTS_WHEN`) from the
  sources' guarded reads: the scheme's options with their scheme (QNSE's EDKF, Pleim-Xiu, the lake, lightning), grid,
  spectral, surface and observation nudging's options with their switches, the p / z level diagnostics' options, the
  adaptive time step's limits, `auxinput4_interval` with `sst_update`, `nwp_history_interval` with
  `nwp_diagnostics`. A default or a value counts for a build only from a case where the option acts there (for a
  few options whose code only the input data reach, as `opt_gla = 2` at glacier cells, only from the cases whose data
  reach it: `DATA_ACTIVE` in `tools/verified_options.py`);
- one `paired` row per option whose values count only together with the value of another option, and one `pair` row
  per build, value and controller value that a case of the build runs: `paired <key>=<key default> <controller>=<controller
  default> <skip>` (`<skip>`: `-` or `!values`, the controller values where the pair is not checked) and `pair <build>
  <key>=<value> <controller>=<controller value> <case>`. Paired are
  `dyn.hybrid_opt` and the boundaries `domain.bc_x` / `domain.bc_y` with `run.case` (the FP32 ideal cases run
  `hybrid_opt = 0` and their own boundaries; the real cases `hybrid_opt = 2`), the composition of the run with
  `run.case`: `feature.restart` (a resumed run, `run.restart_file`) and `feature.decomposed` (`run.tiles`, MPI
  ranks), 0 or 1, and `feature.restart` with `phys.lightning_option`. So an FP32 ideal case with `hybrid_opt = 2`, symmetric or
  open boundaries its case has not run, resumed from a restart file, or decomposed (except `em_quarter_ss`, whose
  2 x 2 case gives the pair), a real run with `hybrid_opt = 0`, and lightning other than 0 in a resumed run are
  refused in the FP32 builds (without `cppwrf.allow_unverified`) until a case of the build runs them.

The classes: a **switch** (an integer or logical option, and `phys.bl_mynn_closure`) is proven value by value; a
**quantity** (a real-valued option such as `radt`, `khdif`, `bucket_mm`, a nudging coefficient; and the integer
magnitudes: counts, intervals, levels, seeds) is proven as a whole, away from its default, by any case of the build
that runs it away from its default; a **signed** quantity (`fdda.dtramp_min`: its sign chooses the ramp before or after
`end_h`) is proven above and below zero separately; `run.case` and `tracers.names` are proven name by name. Paths and
lists (`table_dir`, `press_levels`) and `stoch.hrrr_cycling` (it acts only on resumed runs with SKEBS / SPPT /
RAND_PERTURB, which the model refuses with `hrrr_cycling = .false.`) are not looked at. A case proves a value only where it
reaches the value's code (rule: verified = active case + failing mutant): `tools/verified_options.py` credits a value
only where the options that switch its code on hold (its `acts` rows) and, for code the input data must reach, only from
the cases whose mutants of the value fail (DATA_ACTIVE / DATA_INERT); values with no code of their own (opt_runsub 6
and 7, bl_mynn_mixscalars 1, iccg_method 2) are never proven.

**The rule** (`src/io/verified_options.cpp`; `tools/verified_options.py` is the same in Python). This is its one
complete statement; the README, STATUS, FP32_IDENTITY, the release notes and the changelog link here. It applies in
the FP32 builds only: CPU FP32 (`cpu_sp`), CUDA FP32 identity (`cuda_sp_id`) and the deprecated fast CUDA FP32 build
(`cuda_fast`); the FP64 builds do not apply it. *The rows of a build* are, for CPU FP32 and CUDA FP32 identity, the
build's own rows (cases compared with WRF real\*4 at tolerance 0), and for the fast CUDA FP32 build its own rows
(cases compared by relative L2 error) together with the CUDA FP32 identity build's rows; this holds for the value
rows and the `pair` rows, while the `nodefault` rows are each build's own. A run of an FP32 build is verified in its
options when, in each domain:

1. every option key that the domain's configuration sets (a key with a `key` row of a class other than free, or any
   other key of the sections `[phys]`, `[dyn]`, `[fdda]`, `[stoch]` and `[diags]` besides the ten selectors), and
   every key of a `nodefault` row of the build, whether set or not (unset: at its default),
   1. is switched off by the domain's other options (`smooth_option` without feedback; `km_opt` 0, 1 or 4 without
      diffusion, `diff_opt = 0`; `khdif` without diffusion or with another `km_opt` than 1; `kvdif` without diffusion,
      with a PBL scheme, or with `diff_opt = 2` and another `km_opt` than 1), or
   2. has the key's default value, and the build has no `nodefault` row of the key or the key does not act in the
      domain by its `acts` rows (a key without `acts` rows acts everywhere); a default with a `nodefault` row of the
      build where the key acts is refused, or
   3. has a value away from its default with a row of the build: a row of the same value for a switch, a word
      (`run.case`, `tracers.names`) and a key without a single default (`?` in the table, and a key without a `key`
      row, for which every value counts as away from the default); for a quantity with a default, the build's `*`
      row, which accepts every value away from the default (a signed quantity: `*` above zero, `-*` below). The
      `acts` rows do not enter here: they decide only which cases give rows;
2. and every `paired` row whose controller's value in the domain is not one of the row's `<skip>` values has a `pair`
   row of the build with the domain's two values (each the domain's entry, or the `paired` row's default where the
   domain has none), defaults included. The `paired` rows are `dyn.hybrid_opt` with `run.case` (checked for every
   case), `domain.bc_x` and `domain.bc_y` with `run.case` (not checked for `real`), `feature.restart` and
   `feature.decomposed` with `run.case` (every case), and `feature.restart` with `phys.lightning_option` (every value,
   0 included); `feature.restart` is 1 in a run resumed from a restart file and `feature.decomposed` is 1 in a run
   with more than one patch (`run.tiles` or MPI ranks).

A run that misses 1 or 2 stops at start-up, after the model's specific refusals and the combination check, naming
each missed value, unless `cppwrf.allow_unverified = true` is set; with it the run goes on with a warning, and every
wrfout / wrfrst file carries `option=<build>:<key>=<value>:unverified` for each missed value in
`CPPWRF_UNVERIFIED_OPTIONS` (for a pair, `<value>` is `<key value>,<controller>=<controller value>`). Every stop of
this rule can be overridden that way. The refusals outside this rule are not part of it and each states its own
behaviour: some stop whatever `allow_unverified` is (for example the options
of "Rejected Options and Why" that are not ported), others are unverified guards that the switch also overrides (for
example rules 4 and 5 of the verified combinations and the restart guards of "Restart Files & Resuming
Simulations" in section 9).

WRF's aliases count as the options they stand for: `stoch_force_opt = 1` is `skebs = 1`, `stoch_vertstruc_opt = 1`
is `skebs_vertstruc = 1`, and `prec_acc_opt` equal to its derived value (1 with `prec_acc_dt > 0`, which
`wrf2cppwrf.py` writes) is no entry. Each domain is checked with its own values (a nest's `[d0N]` entries over the
run's, or over its `d0N.config` file; in a nested run `[d01]` entries count for domain 1). The values the model takes
from its input files when the configuration has no key are checked as if it set them: `dyn.hybrid_opt` and
`dyn.hypsometric_opt` from `wrfinput_d01` (the table's defaults are real.exe's 2; an input without a valid
`HYPSOMETRIC_OPT` attribute runs 1 whatever the configuration sets, and that 1 is checked) and `phys.convtrans_avglen_m` from
`namelist.input` (default 30). `phys.num_soil_layers` is checked as the number of soil layers the model runs, which
it takes from the land surface model as WRF does (5 without one and with the slab, 4 for Noah and Noah-MP, 6 or 9 for
RUC: RUC without `num_soil_layers = 9`, or with 4 or 5, runs 6), wherever the domain sets it or
`sf_surface_physics`. An option whose default the sources do not give as one literal (`dyn.diff_opt`,
`phys.num_soil_layers`: the table's `?`) and a key without a `key` row are accepted at the values of the build's rows
only. In a nested run the `cppwrf.allow_unverified` of the run's own configuration applies to every domain, also to
the values a nest's `d0N.config` reads from its input files. Resumed and decomposed runs of the
cases count as runs. Besides the `acts` rows, which decide where a default or a value counts, and the `paired` rows above,
the rule does not pair a value with a scheme or a feature: a value set away from its default is accepted by any row
of the build (a value
of a scheme's option with another scheme too), and `do_radar_ref = 1` has a row from its WSM6 case, where the
model's own refusal covers the other microphysics. The `acts` conditions cover the options listed above, not every
option of every scheme: a default of another scheme option counts from any case of the build that runs it.

A run with another value stops at start-up, after the specific refusals and the combination check, for example:

```
cppwrf: error: this FP32 run sets option values that no suite case of the cuda_sp_id build compares with WRF real*4
(data/verified_options.txt): dyn.smdiv = 0.2 (the cuda_sp_id cases run 0.1 (the default)); use a value the build's
cases run, run the FP64 build (it is not checked against this table), or set cppwrf.allow_unverified = true
(namelist.input: &cppwrf allow_unverified = .true. /) to run it: the files then carry the values in
CPPWRF_UNVERIFIED_OPTIONS
```

With `cppwrf.allow_unverified = true` the run goes on with a warning and every wrfout / wrfrst file carries
`option=<build>:<key>=<value>:unverified` for each such value. `wrf2cppwrf.py` and `cppwrf-check` print a notice
naming the values of a namelist that no case of an FP32 build runs (`Verified option values of the FP32 builds ...`), and
`cppwrf --check-combination` prints the options' verdict after the combination's (`--build cpu_sp` from any binary).
`python3 tools/verified_options.py --unproven` lists per build the option values (and separately the paired values) that
an FP64 suite case sets and the FP32 option rule refuses in that build (no case of the build reaches them). An FP64 case that
sets a value need not exercise it: some of them (`ifsnow = 0`, `vortex_interval`, `max_vortex_speed`) have no active
FP64 case either ([1.8.2's known limitations](RELEASE_NOTES.md#known-issues-and-limitations)). An FP32 suite case adds a value's
row only where it reaches the value's code, when the table is regenerated (`python3 tools/verified_options.py`); a drop-in case counts with its
`DROPIN_LIKE` case's configuration and the options its group's `DROPIN_SETS` lists for its namelist (the suite fails
the case when its translated configuration lacks one of them, or has another value of an option the case's rows come
from); `cppwrf --check-combination` checks each member of an ensemble; the ctest
`verified_options_current` fails when the table is out of date with the cases or the sources, `combo_cases` checks
that the model accepts every suite run of every build and agrees with the Python rule on changed runs, and
`option_guard` checks the refusal, the switch and the files' mark in whole runs. Two test hooks:
`CPPWRF_VERIFIED_OPTIONS_FILE` (a table that replaces the built-in one; one warning line, every file carries
`verified_options_file`) and `CPPWRF_OPTION_RULE_AS=<FP32 build>` (an FP64 build applies that build's rule; it only
adds refusals).

### Rejected Options and Why

CPPWRF runs as one process (OpenMP threads or one GPU), as thread tiles, or as MPI ranks on one machine (section 7,
"Tiles and MPI ranks"; the same bits in every tested layout, unlike WRF, whose result changes with its MPI layout; the
references are one-process WRF runs). The options below stop the translator and the model with
an error, never silently:

| WRF option | Why |
|---|---|
| vortex following without `--vortex-following` (the translator cannot tell the build), `time_to_move` with prescribed moves, vortex following with more than one nest, moves of a nest of a nest, of a nest with nests or siblings, or in a decomposed run (prescribed moves are ported, section 6), vertical nest refinement, nests with their own start or end time (a missing `start_*` / `end_*` entry of a nest is WRF's Registry default, not domain 1's value; with `run_*` a nest whose `end_*` is before domain 1's stop time stops early in WRF) | not ported |
| nests in ideal cases; Noah-MP with nests in the FP32 build with `opt_crop` or `opt_irr` other than 0 | not ported; Noah-MP nests run in FP64 against WRF 4.8.0 -r8 with the Registry fix of the Noah-MP integer fields' nest interpolation (stock -r8 aborts at the nest's start) and in FP32 against stock WRF real\*4 (which passes the INTEGER cropcat, pgsxy and IRNUM\* through the same REAL arguments without an overrun); with crops or irrigation real\*4 interpolates those integers' bits as REAL (no reference) |
| Noah-MP (`sf_surface_physics = 4`) on a nest in a decomposed run (`run.tiles` or MPI ranks) | not verified (no suite case; the model stops) |
| `io_form_*` other than 2, `nocolons`, auxiliary input streams with a file, and (unless `cppwrf.allow_unverified`) auxiliary history streams, other than auxhist3 (output_diagnostics), auxhist22 / auxhist23 (z_lev_diags / p_lev_diags), wrflowinp (sst_update), wrffdda (grid_fdda), wrfsfdda (auxinput9, grid_sfdda) and auxinput2 (fine_input_stream = 2) | CPPWRF reads and writes NetCDF; WRF writes no other stream by default |
| `restart = .true.` in a direct `wrf2cppwrf.py` translation | Use `cppwrf-wrf` or `cppwrf-run` to resume from WRF's NetCDF restart files. See [Restart Files](#restart-files--resuming-simulations) for the INI interface. |
| `non_hydrostatic = .false.`, `rk_ord` 2, `use_theta_m = 0`, `h_sca_adv_order` / `v_sca_adv_order` different from `h_mom_adv_order` / `v_mom_adv_order` on any domain, `spec_exp` != 0 | not ported |
| `km_opt` 5 (SMS-3DTKE) on nests, with run.tiles / run.ranks, with the adaptive time step, with `zadvect_implicit` > 0, with sf_sfclay_physics 0 or 91 | refused even with `allow_unverified` when SMS-3DTKE is active (`diff_opt != 0`) |
| BEP and BEP+BEM (`sf_urban_physics` 2, 3) with run.tiles / run.ranks, `fractional_seaice = 1` or `sf_sfclay_physics` other than 1, on a wrfinput with NUDAPT morphology at an urban point (HEIGHT_HISTOGRAMS, BUILD_AREA_FRACTION, BUILD_SURF_RATIO or BUILD_HEIGHT > 0), with the urban classes 1 / 3 or with a class-2 urban point and an URBPARM.TBL whose class 2 street directions / widths, building widths or building heights and their percentages differ from WRF 4.8.0's (the cases run class 2 of that table only) | not verified (refused; the input checks by the model only) |
| `sf_ocean_physics` 1 or 2 with `fractional_seaice = 1` | not verified (refused) |
| `zadvect_implicit` > 0 (IEVA) with the adaptive time step, WENO advection (`moist_adv_opt` / `scalar_adv_opt` 3, 4, `momentum_adv_opt` 3), `moist_adv_opt` or `scalar_adv_opt` 0, `km_opt` 2 / 3 or passive tracers | not verified (refused) |
| `zadvect_implicit` > 0 (IEVA) with `km_opt` 1 (suite cases IEV / IEVK run `km_opt` 4) | not verified (refused unless `allow_unverified`; the files then carry `zadvect_implicit:km_opt=N:unverified`) |
| `hrrr_cycling = .false.` with `restart = .true.` and `skebs` (or its alias `stoch_force_opt = 1`), `sppt` or `rand_perturb` | not ported (WRF then draws new seeds from the namelist; CPPWRF keeps the restart file's; refused by the translator, and by the model when a run translated with `hrrr_cycling = .false.` (`[stoch] hrrr_cycling = false`) is resumed with `run.restart_file`) |
| `mp_physics` other than 0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 14, 16, 17, 18, 28, 50, 51 (97: the legacy Goddard 3-ice scheme, 9: Milbrandt-Yau, 15: Ferrier-Aligo with advected rime factor, 95: the old Eta Ferrier, 19 / 21 / 22: NSSL single-moment and without hail, 24: WSM7, 26: WDM7, 40: Morrison with aerosols, 52 / 53: P3 with two ice categories / three-moment ice, 106: WSM6R) | not ported |
| `sf_surface_physics = 3` with `mosaic_lu` / `mosaic_soil` 1, `fractional_seaice = 1`, `sst_update = 1`, `sf_sfclay_physics = 5`, nests with 6 soil levels / MYJSFC / the MYJ PBL, or input from `cppwrf_real` | not ported (RUC's mosaic and fractional sea-ice branches, MYNNSFC's RUC branches, the nest interpolation of its fields, cppwrf_real's RUC soil levels) |
| `mp_physics = 2` (Lin) with `do_radar_ref = 1` or `nwp_diagnostics = 1`, `progn = 1`, with the MYNN or ACM2 PBL or in the ideal cases | not ported (refl10cm_lin is DOUBLE PRECISION, quad in a -r8 WRF; Liu's autoconversion with QNDROP) |
| `do_radar_ref = 1` with `mp_physics = 3 / 4`, WSM3 / WSM5 in the ideal cases | not ported (WSM5's refl10cm_wsm5 is DOUBLE PRECISION, quad in a -r8 WRF; WSM3 has no reflectivity) |
| `mp_physics = 14 / 16` (WDM5 / WDM6) in the ideal cases or with `do_radar_ref = 1`; WDM6 without surface-layer, land-surface, PBL or cumulus physics | not ported (refl10cm_wdm5 / _wdm6 are DOUBLE PRECISION, quad in a -r8 WRF; WDM6 reads the land mask XLAND of the column physics) |
| `mp_physics = 18 / 17` with a non-default `nssl_*` option (`nssl_2moment_on 0`, `nssl_hail_on 0 / 2`, `nssl_density_on 1`, `nssl_ccn_on 0`, `nssl_3moment`, `nssl_cccn`, `nssl_alpha*`, `nssl_cno*`, `nssl_rho_*`, `nssl_icdx*`, `nssl_ssat_output`), the `&nssl_mp_params` group, the ideal cases or a domain decomposition in x | not ported (the kernel is ported for the default settings; NSSL's gather batches follow WRF's tile rows) |
| `mp_physics = 50 / 51` in the ideal cases or with `do_radar_ref = 1` | not ported (REFD_MAX); 51 on FP32 nests has no real\*4 reference (the verified-combination gate stops it; 50 is verified there: P3N3 / P3N3R) |
| `mp_physics = 5` (Ferrier-Aligo) with more than one nest (`max_dom > 2`), with the ocean mixed layer on nests, on a nest from input stream 2 (`fine_input_stream = 2`), with the adaptive time step, `do_radar_ref = 1` / `nwp_diagnostics = 1`, RRTMG with `icloud = 0`, with the ACM2 PBL, in the ideal cases or without surface-layer, land-surface, PBL or cumulus physics | not ported (not proven with ACM2 or with more than one nest (fer_hires_init's DTPH is a module value set by the domain initialised last); WRF computes no REFL_10CM for it; RRTMG's FER_MP_HIRES branch passes qc / qi outside its icloud test; SR goes to the column physics) |
| `mp_physics = 7` (Goddard 4-ice) with nests, in the FP32 build, with the adaptive time step, `nwp_diagnostics = 1`, radiation other than RRTMG LW and SW, `swint_opt = 2`, with the MYNN or ACM2 PBL, in the ideal cases or without surface-layer, land-surface, PBL or cumulus physics | not ported (not proven with MYNN or ACM2; no nest interpolation of its RE_*_GSFC / ACPHYS\* and not proven on nests; no real\*4 reference; diagnostic_output_nwp has no NUWRF4ICESCHEME case; the Goddard radiation (5) is not ported, the others are not proven with it; FARMS with mp_physics 7 is an error in WRF; its CCN reads the land mask XLAND of the column physics) |
| `progn = 1`, `do_radar_ref = 1` with `mp_physics = 10`, `mp_physics = 10` in the ideal cases | not ported (prognostic droplet number needs module_mixactivate; Morrison's 10 cm reflectivity is DOUBLE PRECISION, quad in a -r8 WRF) |
| `cu_physics` other than 0, 1, 2, 3, 5, 6, 11, 16 (93 Grell-Devenyi, 10 KF-CuP and 99 old Kain-Fritsch are not ported); `aercu_opt` > 0 and `kf_edrates` 1 | not ported |
| `bl_pbl_physics` other than 0, 1, 2, 4, 5, 7, 8, 11 (e.g. GBM, 12); `shcu_physics` | not ported |
| `bl_pbl_physics` 11 (Shin-Hong) on nests, or with `shinhong_scu_mixing` and `shinhong_nonlocal_flux` both `.true.` | not ported (proven on one domain; with both options WRF reads another column's or uninitialised mass-flux coefficients). Shin-Hong follows WRF's fix of the uninitialised input TKE (wrf-model/WRF PR #2376, in v4.8.1); stock WRF 4.8.0 output of TKE_PBL and EL_PBL is not reproducible there, the verification references are WRF 4.8.0 with that one patch. |
| `sf_sfclay_physics` 91 and other values; `sf_lake_physics` other than 0, 1; the lake model with the slab or RUC LSM, on moving nests, on FP32 nests with an LSM other than Noah, or with lake options differing between the domains (also the lake on some domains only), with the adaptive time step, `sst_update`, `sst_skin` or `fractional_seaice`, on input with LAKEFLAG = 0 or with the lake depth of WPS in use (LAKE_DEPTH_FLAG = 1 and `use_lakedepth = 1`) | not ported |
| BEP with a PBL other than YSU or BouLac (e.g. MYJ), BEP+BEM with a PBL other than YSU, BEP and BEP+BEM on nests, with the adaptive time step or with `use_wudapt_lcz = 1`, BEP+BEM's green roofs (GR_FLAG = 1) and roof photovoltaic panels (PV_FRAC_ROOF not 0), the UCM with another land-surface model than Noah, on moving nests, on nests with `use_wudapt_lcz = 1` or another `sf_urban_physics` per domain, restarts with `use_wudapt_lcz = 1`, `slucm_distributed_drag`, `distributed_ahe_opt`, NUDAPT morphology input (BUILD_HEIGHT > 0 in the wrfinput), URBPARM.TBL options other than the defaults (green roofs, trees, irrigation, anthropogenic heat, CH_SCHEME 1, TS_SCHEME 2, ...); cppwrf_real with urban input | not ported |
| `sf_sfclay_physics` 7 without ACM2 or without Noah / the Pleim-Xiu LSM, with `fractional_seaice = 1` or `isfflx = 0` | not ported (the Pleim-Xiu surface layer is verified with ACM2 over Noah and the Pleim-Xiu LSM; its sea-ice wrapper is not ported) |
| `sf_sfclay_physics = 4` without the QNSE PBL or with `fractional_seaice = 1` | not ported |
| `sf_surface_physics` 5, 8 (CLM, SSiB) | not ported |
| `sf_surface_physics = 7` with `pxlsm_soil_nudge = 1`, nests, `fractional_seaice = 1`, `sst_update` / `sst_skin` / `tmn_update` 1, urban or lake physics, without `sf_sfclay_physics = 7` and ACM2, or input from `cppwrf_real` | not ported (the soil nudging's wrfsfdda analyses and SMASS, the nest interpolation of LANDUSEF / SOILCBOT / IMPERV / CANFRA; cppwrf_real's 2-layer soil) |
| Noah-MP `opt_runsrf` / `opt_runsub` 5 (MMF groundwater) and 8 (dynamic VIC; WRF 4.8.0 reads an uninitialised local there), `opt_infdv`, `opt_alb` 3 (SNICAR), `opt_soil` 2-4 / `opt_pedo`, `opt_crop`, `opt_irr` / `opt_irrm`, `opt_tdrn`, `opt_wetland` 2, `dveg` 10 | not ported (their input fields: soil texture / composition, crop, irrigation and tile-drainage maps, groundwater and wetland parameters) |
| MYNN with `fractional_seaice = 1`; `bl_mynn_edmf` 2, `bl_mynn_edmf_dd`, `bl_mynn_mixnumcon`, `bl_mynn_mixaerosols` 0, `bl_mynn_output` 2, other `bl_mynn_closure` values, `sf_mynn_sfcflux_land` 4 / `_water` 5 | not ported |
| `mp_physics = 28` with `wif_input_opt = 2`, `use_aero_icbc`, `qna_update`, `dust_emis` or MYNN | not ported |
| the Dudhia shortwave with Grell-Freitas and `cu_rad_feedback` | wrf.exe writes NaN cloud fractions there |
| `ra_lw_physics` / `ra_sw_physics` other than 0, 1, 4; a longwave scheme without a shortwave scheme or the reverse; `aer_opt` 1-3 without the RRTMG shortwave, on nests or with the adaptive time step; `aer_opt = 3` without `mp_physics = 28`; `aer_aod550_opt`, `aer_angexp_opt`, `aer_ssa_opt`, `aer_asy_opt` = 2 (auxinput15) | not ported; wrf.exe stops |
| `nwp_diagnostics = 1` without specified boundaries | not ported (cal_helicity's other boundary branches) |
| `nwp_diagnostics = 1` with another microphysics scheme than WSM6 (6), or a `tslist` file, in the FP32 build | not proven (no WRF real\*4 reference: identical to WRF -r8 in FP64 only; the FP32 build stops). `nwp_diagnostics = 1` with WSM6 is proven in FP32 (suite case NWP1 against WRF real\*4) |
| `do_radar_ref = 1` with another microphysics scheme than WSM6 (6) in the FP32 build | unverified (no WRF real\*4 reference; Thompson's `calc_refl10cm` mixes REAL and DOUBLE PRECISION in vectorised loops): the FP32 build stops unless `cppwrf.allow_unverified = true`, which runs it and marks the files in `CPPWRF_UNVERIFIED_OPTIONS` |
| `p_lev_diags` / `z_lev_diags` with moving nests, run.tiles / run.ranks, in a resumed nested run or at a restart time that is not a multiple of `auxhistN_interval` | not ported |
| `zadvect_implicit = 1` on nests or with run.tiles / run.ranks | not ported (IEVA runs one domain as one patch) |
| `bl_pbl_physics = 0` on a nest under MYNN or EEPS, with MYJSFC or QNSESFC (`sf_sfclay_physics` 2 or 4) or on a moving nest; a nest value other than domain 1's or 0 | refused (wrf.exe stops under MYNN / EEPS and for other values; MYJSFC allocates TKE_PBL but no PBL scheme computes it on the LES nest. QNSESFC reads TKE_PBL without allocating it there) |
| `lightning_option` on nests, with run.tiles or in an MPI run (any rank count, with or without run.ranks) or with the adaptive time step; option 11 with cumulus other than Grell-3D; `iccg_method` 1 / 3 / 4 | not ported (WRF -r8 stops with iccg_method 1: its IC:CG message overflows 80 characters; proven on one patch of one domain against WRF -r8 / -r8d8: suite cases LTN1, LTN1B, LTN2, LTN3, LTN11, and WRF real\*4: LT1, LT1B, LT2, LT3, G3L; the CRM options count cells over WRF's patch) |
| `do_avgflx_em`, `do_avgflx_cugd` and the other diagnostic packages | not ported (the averaged fluxes) |
| `iau`, `dyn_lightning_option`, `swint_opt = 2` (FARMS), `swint_opt = 1` without the RRTMG shortwave, on nests or with the adaptive time step, `seaice_thickness_opt`, `seaice_snowdepth_opt`, `ra_call_offset`, `shalwater_z0`, `scm_force_flux`, spectral nudging (`grid_fdda = 2`) in FP64 builds and on nests, FASDAS (`grid_sfdda = 2`), observation nudging (`obs_nudge_opt`) on grids other than Lambert conformal, with tiles or MPI ranks or with the adaptive time step, stochastic physics (`&stoch`) in FP64 builds, on nests, with tiles or MPI ranks, `multi_perturb`, `perturb_bdy`, `perturb_chem_bdy`, chemistry | not ported |
| `cu_physics`, `ra_lw_physics` / `ra_sw_physics` or `bl_pbl_physics` without both a surface layer (`sf_sfclay_physics`) and a land surface model (`sf_surface_physics`); one of these two without the other | not ported (wrf.exe runs them: module_physics_init.F's sfclay_select and sfc_select do nothing for 0; CPPWRF's column physics runs its schemes over a surface layer and a land surface model) |
| `sst_update = 1` without surface-layer, land-surface, PBL, cumulus or radiation physics | not ported (WRF still reads wrflowinp into SST, VEGFRA, LAI, ... of the history output; CPPWRF reads it with the column physics suite) |
| `omlcall` (WRF stops: renamed `sf_ocean_physics`); the ocean mixed layer or the 3-D PWP ocean with another surface layer or land surface model, the lake model, `sst_update`, `sst_skin`, `fractional_seaice = 1`, the adaptive time step, moving nests or a nest from input stream 2 (`fine_input_stream = 2`); the ocean mixed layer on nests with `oml_hml0` <= 0, with Ferrier-Aligo (`mp_physics = 5`) or in FP32; the 3-D PWP ocean on nests or with tiles / MPI ranks | not ported (no reference run; the nest's H0ML from the parent's interp_mask_field and the nest's OM_\* fields are not ported; WRF's DPWP depends on the patch) |
| cppwrf_real with `sf_lake_physics` /= 0, `sf_ocean_physics = 2`, `seaice_albedo_opt = 2`, `seaice_snowdepth_opt = 1` or `seaice_thickness_opt = 1` | not ported (real.exe's LAKE_DEPTH, the PWP ocean's OM_\* profiles, ALBSI, SNOWSI, ICEDEPTH and their flags) |
| the adaptive time step with `adaptation_domain` > 1, more than two domains, a one-way nest, a nest in a decomposed run, a nest from input stream 2 (`fine_input_stream = 2`) or a nest over a lateral boundary time (a run as long as `interval_seconds`, or a step shortened to reach a boundary time while a nest runs), BEP or BEP+BEM (`sf_urban_physics` 2 or 3), `sst_update`, `sst_skin`, `tmn_update`, `grid_fdda`, ideal cases or `output_diagnostics` | not ported |
| `sst_skin = 1` or `tmn_update = 1` with a land surface model other than Noah | not ported (no reference run); `tmn_update` resumes from wrfrst files only (NYEAR, NDAY) |
| a wind across a symmetric wall (ideal cases) | WRF's solution breaks down within a minute there (the wall keeps the normal velocity while the sign of `muu` flips) |
| real-data runs with `periodic_*`, `open_*` or `symmetric_*` sides | WRF's channel set-up is not ported; WRF stops with the others |

The translator prints the reason with each error. [STATUS.md](STATUS.md) ("Not yet implemented") keeps the list current.

---

## 6. Nested Domains

CPPWRF runs WRF's static nests: one-way (`feedback = 0`) and two-way (`feedback = 1`, `smooth_option` 0, 1, 2),
several children of one parent and nests inside nests, odd `parent_grid_ratio` and any `parent_time_step_ratio`, each
nest reading its own `wrfinput_d0N` (`input_from_file = .true.`, as real.exe or cppwrf_real makes them), through
input stream 0 or, with `fine_input_stream = 2` and `io_form_auxinput2 = 2` (`[d0N] fine_input_stream = 2`), through
input stream 2: the nest then takes only the Registry i2 fields (terrain, map factors, land use, soil and surface
fields) from its file and its atmosphere from the parent's interpolation (case FIS3: two domains, two-way, the P4
physics; not with moving nests, a decomposed run, more than two domains, a one-way nest, column physics missing on
either domain, the UCM, the lake model, land surface models other than Noah, cumulus other than Kain-Fritsch
(cu_physics 1), the MYJ / QNSE surface layers (sf_sfclay_physics 2, 4), the MYNN PBL (bl_pbl_physics 5, 6), km_opt
2 / 3, a microphysics with number concentrations (Thompson, Morrison, WDM, NSSL, P3, ...), Ferrier-Aligo (mp_physics
5), the ocean mixed layer (sf_ocean_physics 1) or the adaptive time step, which the model and the translator refuse). The parent
forces the nest boundary as WRF's `med_nest_force` does (`bdy_interp1`, SINT), and two-way nests feed back with
`copy_fcn` and the sm121 / smdsm smoothers, `blend_terrain` and `adjust_tempqv`. `cu_physics`, `cudt`, `radt`, `bldt`,
`cu_rad_feedback`, `bmj_rad_feedback` and `prec_acc_dt` may differ between domains, and a nest's `bl_pbl_physics` may be 0 under
a PBL parent (an LES nest, as WRF's `namelist.input.pbl-les`); the other physics options are the same on every
domain, as the translator checks. Each domain's files go to `output.dir/d0N`. A nested configuration from the translator has a `[domains]` section and one
`[d0N]` section per nest (section 8). Every domain writes its own `wrfout_d0N` and `wrfrst_d0N` files, identical to
WRF's (cases N1, N2, N3, N3sib, N3gc of [STATUS.md](STATUS.md)). [NESTING.md](NESTING.md) and [NEST_NUMERICS.md](NEST_NUMERICS.md) describe the port.

**Moving nests (prescribed moves).** `num_moves`, `move_id`, `move_interval`, `move_cd_x`, `move_cd_y` and
`corral_dist` run as a dmpar wrf.exe (one MPI rank) built with "preset moves" (configure's nesting option 2,
`-DMOVE_NESTS`) runs them: after the nest's feedback, when its clock reaches `move_interval` minutes from the run's
start, the nest moves by one parent cell (`move_cd_x`, `move_cd_y` in -1, 0, 1); each move is used
once, and a move that would bring the nest within `corral_dist` parent cells of domain 1's edge is cancelled in that
direction ("MOAD can not move"). The nest's fields are shifted, the new strip is interpolated from the parent (every
Registry "d" field, WRF's `med_interp_domain`), `start_domain` runs on the moved nest (its physics initialisation on
the new points) and the time levels are copied, as `med_nest_move`; the output's `I_PARENT_START` / `J_PARENT_START`
follow the move. Supported: a nest of domain 1 without nests of its own and without siblings, `parent_grid_ratio` up
to 3, at least 5 parent cells (plus 5 beyond the nest) from domain 1's edges, the moving nest with the column physics
(a surface layer, land surface, PBL or cumulus scheme) of mp_physics 0 / 6 / 8, cu_physics 0 / 1 / 6 / 16,
bl_pbl_physics 0 / 1 / 2, sf_sfclay_physics 0 / 1 / 2, sf_surface_physics 0 / 2, ra_lw / ra_sw_physics 0 / 4, without
urban physics, fractional_seaice, sst_update, tmn_update, usemonalb, gwd_opt on the moving nest (domain 1's gwd_opt
is fine), the terrain options and grid_fdda (the translator and the model check these before the first step), in a
run without tiles or MPI ranks, without the adaptive time step and not resumed from a restart file, on the CPU and the
GPU; Thompson, Tiedtke, New Tiedtke and MYJ / Eta on a moving nest in FP64 only (the FP32 build refuses them) and
not with vortex following. Not proven and refused: a moving nest whose cu_physics differs from domain 1's, Tiedtke /
New Tiedtke with cudt > 0, Noah with NLCD40 land use or with rdmaxalb = .false. on the moving nest. The
suite cases MV1 (four moves, 3 parent steps and 1 h) and MV2 (moves cancelled by the corral) are identical to WRF's
dmpar runs (one MPI rank, preset moves) on both domains at tolerance 0 in CPU and CUDA FP64. Both cases also match in CPU FP32
and CUDA FP32 identity against WRF real\*4. MNC (WRF's CONUS suite with gwd_opt 1 on domain 1) and MNT (the tropical suite) with MV1's
moves match WRF -r8 -fdefault-double-8 on the CPU and in CUDA FP64 ([STATUS.md](STATUS.md)).
`time_to_move` with prescribed moves is rejected.

**Vortex-following nests.** A wrf.exe built with vortex following (configure's nesting option 3,
`-DMOVE_NESTS -DVORTEX_CENTER`) moves the nest toward the lowest `track_level` height instead of reading the
prescribed moves: translate its namelist with `tools/wrf2cppwrf.py --vortex-following` (or run
`tools/cppwrf-wrf --vortex-following`; the namelist cannot say how WRF was built), which writes `[domains]
vortex_following = true` and the non-default `track_level` (Pa, one value),
`vortex_interval` (minutes between centre searches), `max_vortex_speed` (m/s, the search box around the last centre),
`time_to_move` (minutes before the first move) and `corral_dist` per nest. After each parent step the centre is
searched again when the vortex alarm rings, and the nest moves by one parent cell toward it while it is at least one
parent cell from the nest's centre ([NESTING.md](NESTING.md), "Vortex-following nests"). The output, the restrictions and the
physics are those of the prescribed moves above, with one nest (`max_dom = 2`) and no restart file written within the
run. The suite cases VX1 and VX2 are identical to WRF's dmpar runs built with vortex following (one MPI rank) on
both domains at tolerance 0 in CPU and CUDA FP64. Both also match in CPU FP32 and CUDA FP32 identity
against WRF real\*4 ([STATUS.md](STATUS.md)). In FP32, VX2 uses `cppwrf.allow_unverified` because its `vortex_interval` and
`max_vortex_speed` do not affect the moves.

---

## 7. GPU Runs

A CUDA build (`-DCPPWRF_ENABLE_CUDA=ON`) runs the whole model on one NVIDIA GPU: the dynamics, the column physics,
RRTMG and the nests share their kernels with the CPU build (`parallel_for` / `column_for` with `CPPWRF_HD` functors).
The RRTM longwave runs on host threads. The input, the configuration and the output files are the same as for the
CPU build.

- **FP64** (`-DCPPWRF_DOUBLE=ON`) uses `--fmad=false` and the device glibc math ports in the exact
  comparisons with WRF v4.8.0 (gfortran 14.2, glibc 2.41, one process, `-r8` with case-specific flags).
  Verified CUDA configurations ran on Tesla T4 (sm_75), L4 (sm_89), A100 (sm_80) and RTX PRO 6000 Blackwell
  (sm_120), with nvcc 13.1.115 since v1.7.0. See [STATUS.md](STATUS.md) for current results, including omitted and failed checks.
  For 1.8.2, the 697 CUDA FP64 checks were credited across a G4 and a T4
  (G4 summary: 695 passed, 2 failed; credited: 686 on the G4, sm_120, and 11 rerun on the T4, sm_75, after a runner
  staging error) and the 1.8.2 CUDA FP32 identity suite passed 354/354 on an L4 (sm_89).
- **FP32** (`-DCPPWRF_DOUBLE=OFF`) defaults to identity mode. The [FP32 case list](FP32_IDENTITY.md) gives the
  verified cases against the WRF v4.8.0 default real\*4 reference (gfortran 14.2, glibc 2.41, one process).
- **FP32 fast mode** (`-DCPPWRF_DOUBLE=OFF -DCPPWRF_CUDA_FP32_IDENTITY=OFF`; deprecated in 1.8.0, to be removed in 1.9.0; excluded from release GPU proofs since 1.8.0 (see [STATUS.md](STATUS.md))): opt-in, with CUDA's math library and
  FMA contraction (except in RRTMG's batch kernels, Thompson, Morrison, P3, NSSL and the physics drivers with the
  schemes compiled in them; list in [Required Flags and Determinism](#required-flags-and-determinism)). In the v1.3.0 paper benchmark (`9f9bb77`, Colab G4 RTX PRO 6000 Blackwell, history off), identity takes 2.1 to 18.0 % longer in steady stepping (identity time / fast time - 1). Its difference from WRF real\*8 is of the size of stock
  WRF real\*4's ([FP32_ACCURACY.md](FP32_ACCURACY.md): the measurement, its method and tools/verify/fp32_accuracy.py, which compares
  any two sets of wrfout files). It also installs as the `gpu-fp32` flavour.
- **Memory.** [GPU memory](#gpu-memory) describes the buffers and how to measure them for your case.

### Tiles and MPI ranks (domain decomposition)

One domain, and its nests, can run as P x Q *patches* ([MPI.md](MPI.md) has the design). A patch is a rectangle of the
horizontal grid with its own memory: its points plus a halo of 3 points, not the whole domain. A patch is run by a
*worker*, of one of two kinds that share all of the decomposition code (src/core/tiles.hpp):

- **Tiles**: `run.tiles = PxQ` (or `CPPWRF_TILES=PxQ`), host threads of one process, each with its own fields, its
  own CUDA stream and device (`CPPWRF_TILE_DEVICES`; by default every tile on the one GPU).
- **MPI ranks**: a build with `-DCPPWRF_MPI=ON` under `mpirun`, one patch per rank:

```bash
cmake -B build-mpi -DCMAKE_BUILD_TYPE=Release -DCPPWRF_DOUBLE=ON -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_MPI=ON
cmake --build build-mpi -j --target cppwrf
OMP_NUM_THREADS=4 mpirun -np 6 build-mpi/cppwrf configs/real_p4_r8.ini                 # 2 x 3 patches
CPPWRF_RANKS=3x2 OMP_NUM_THREADS=4 mpirun -np 6 build-mpi/cppwrf configs/real_p4_r8.ini
# a CUDA build with CPPWRF_MPI: two ranks on one GPU, or one GPU per rank
CPPWRF_RANK_DEVICES=0 mpirun -np 2 build-cuda-mpi/cppwrf CONFIG.ini
CPPWRF_RANK_DEVICES=0,1 mpirun -np 2 build-cuda-mpi/cppwrf CONFIG.ini
```

  The layout is `run.ranks = PxQ` (or `CPPWRF_RANKS`), P patches along x times Q along y with P Q = the rank count;
  without it the most square layout with P <= Q, as WRF's. Each rank uses `OMP_NUM_THREADS` threads (CPU build), so
  ranks times threads should not exceed the cores. The same binary without `mpirun` (or with one rank) runs as one
  process. `run.tiles` in an MPI run is an error. At the end the run prints the ranks' peak host memory. GPU
  builds: `run.gpu_aware_mpi = auto | on | off` (default auto) chooses whether the halo exchanges hand device buffers
  to a GPU-aware MPI or stage through pinned host buffers; rank 0 prints the choice. The results do not depend on it.

Inside a time step a worker computes only the points it owns (the edge patches also own the last faces and the
lateral halos). The workers meet in halo exchanges (every halo fill first receives, from the neighbouring workers,
the points they own within 3 points of the patch, and the sources of a periodic wrap), in the domain-wide
reductions (maxima; sums in the order of a run with one patch) and in the output: **one worker (patch 0) writes
every file**, from fields gathered one at a time, so the files are those of a run with one patch, in `output.dir`.
A point is always computed by one worker from the values a run with one patch has, so **the result is the same
bits for every tested worker count and layout** ([MPI.md](MPI.md); decomposed nests only in the tested layout): CPU FP64 = one-process WRF real\*8, CUDA FP64 the same; WRF's own MPI
runs do not have this property ([PERF.md](PERF.md)). Nested runs decompose every domain into the same P x Q patches of
its own grid; the nest forcing and the feedback read, from the other domain's fields, the box over the worker's
patch.
Without `run.tiles` and outside `mpirun` nothing of this runs.

Limits: a worker's memory is its patch's fields; a real-data start reads only the patch's window of wrfinput's
3-D variables, but the 2-D variables, the wrfbdy records, a restart file's fields (one at a time) and the ideal
cases' initial arrays are whole on every worker while they are read, the lateral boundary slabs are whole edges,
and the writer holds the output frame it writes (memory that does not shrink with the worker count). CUDA tiles launch without graphs. MPI ranks can use graph segments between halo exchanges. A
patch must be at least 3 points wide; a 2-D (x-z) domain has one patch along y (`run.ranks = Nx1`), a y-z domain
one along x. `CPPWRF_TILE_CHECK` is for tiles without nests. Proved: the layouts and cases of [MPI.md](MPI.md), section
5, on one machine, and two GPUs of one node ([MPI.md](MPI.md), section 6); runs on several nodes have not been made
([MPI.md](MPI.md), section 7).

The suite's cases `*_tPxQ` (tests/verify/cases/85_tiles.py) run other cases as tiles against the same WRF
references; `tools/colab/colab_tiles.sh` runs suite cases with several tile layouts and the check on a Colab
runtime, `tools/colab/colab_mpi.sh` runs suite cases under `mpirun` with several rank layouts (CPU, and
`--gpu-cases` with several ranks on the runtime's GPU), each against the WRF references and byte for byte against
the run with one rank; `tools/bench/colab_bench.sh --scaling` measures the strong scaling next to WRF dmpar.

### Ensembles (several members in one process)

An `[ensemble]` section runs several members, each a whole single-domain run of the configuration with its own
overrides, in one process ([ENSEMBLE.md](ENSEMBLE.md)):

```ini
[ensemble]
members = 3
member1 =                                    ; the configuration as it is
member2 = phys.mp_physics=6 | moist.species=qv,qc,qr,qi,qs,qg
member3 = real.dir=/data/run_perturbed_b
mode = threads                               ; threads (default) | sequential
```

`memberI` lists `section.key=value` overrides separated by `|`, applied after the command line's `--set`. Member I
writes to `<output.dir>/memberI` unless its overrides set `output.dir`. With `mode = threads` every member runs on
its own host thread, with its own CUDA stream, CUDA graphs and fields on the one GPU (one stack reserve and one copy
of the shared tables for all); the members' host work (input, output, boundaries) runs one member at a time, their
time steps at the same time. Every member's files are byte-identical to the member run alone
(`cppwrf ens.ini --set ensemble.member=I` runs member I alone into the same directory). Not yet: nested members,
tiles or MPI ranks in an ensemble.

---

## 8. Configuration Reference (INI Keys)

### Configuration Keys Table
The options of the CPPWRF runtime are cataloged below, along with their type, default and WRF equivalent; the complete
list of keys comes from the sources (`src/cases/config_keys.cmake`, below).

A key of the configuration file or of `--set` that CPPWRF does not read anywhere (a misspelled key, a key in the
wrong section, an option that is not ported) is an error at start-up (`unknown configuration key 'phys.mp_physic'`);
a known key the run does not read (an option of a scheme it does not use) is accepted with the warning
`unaccessed config key`, as WRF accepts namelist entries it does not need. The list of keys
comes from the sources at build time (`src/cases/config_keys.cmake`). `[domains]` keys are checked when the run is
nested; a `[d0N]` key reaches that domain's configuration and is checked there.

| Section | Key | Type | Default | Description | WRF Equivalent |
|---|---|---|---|---|---|
| `[run]` | `case` | string | *required* | Simulation case (`real`, `em_hill2d_x`, `em_quarter_ss`, `em_squall2d_x`, `em_squall2d_y`, `em_grav2d_x`, `straka`, `squall2d`, `warm_bubble`, `rest_state`, `igw`) | `ideal_case` |
| `[run]` | `run_time` | double | `0.0` | Total simulation duration in seconds | `run_days/hours/minutes/seconds` |
| `[run]` | `restart_file` | string | `""` | Path to NetCDF restart file (`restart_*.nc`) to resume execution | `restart` / restart filename |
| `[run]` | `start_date` | string | `"2000-01-01_00:00:00"` | UTC start timestamp string: the simulation start (a run resumed from a wrfrst file takes the file's `SIMULATION_START_DATE`) | `start_year/month/day/hour/etc` |
| `[run]` | `stop_on_nonfinite` | bool | `true` | Stop when a diagnostic step finds a NaN / Inf (false: go on, as WRF does) | none |
| `[run]` | `check_nonfinite_every_step` | bool | `false` | Look for NaN / Inf after every step (default: on the `output.diag_interval` steps); the message names the first non-finite field and point | none |
| `[run]` | `tiles` | string | `"1"` | `PxQ` (or `P`): the domain as P x Q tiles, host threads of one process (section 7, "Tiles and MPI ranks") | none |
| `[run]` | `ranks` | string | `""` | `PxQ`: the layout of an MPI run's ranks (P Q = the rank count; default the most square with P <= Q) | `nproc_x`, `nproc_y` |
| `[cppwrf]` | `allow_unverified` | bool | `false` | Run options below the verified tier (`data/option_tiers.txt`: column_verified, unverified), combinations no suite case runs (`data/verified_combos.txt`, section 5 "Verified combinations") and, in an FP32 build, what [the option-value rule](#option-values-of-the-fp32-builds) refuses (`data/verified_options.txt`); without it such a run stops, naming the option, value and tier, the combination and the nearest verified one, or the option values. It does not override the refusals that stop whatever it is set to. With it: a warning each and the global attribute `CPPWRF_UNVERIFIED_OPTIONS` (`mp_physics=4:column_verified;combination=...:unverified;option=cuda_sp_id:phys.ifsnow=0:unverified`) in every wrfout / wrfrst file ([STATUS.md](STATUS.md)) | `&cppwrf allow_unverified = .true.` (read by the translator and cppwrf_real; wrf.exe skips the group) |
| `[run]` | `restart_any_commit` | bool | `false` | Resume from a CPPWRF `restart_*.nc` file written by another commit | none |
| `[real]` | `dir` | string | *required (real)* | Directory containing `wrfinput_d01` and `wrfbdy_d01` | WRF run directory |
| `[real]` | `wrfinput` | string | `"wrfinput_d01"` | Name of initial condition NetCDF file | `wrfinput_d01` |
| `[real]` | `wrfbdy` | string | `"wrfbdy_d01"` | Name of boundary condition NetCDF file | `wrfbdy_d01` |
| `[real]` | `bdy_interval` | double | `0.0` (auto) | Boundary condition update interval in seconds (0 = auto-detected from file) | `interval_seconds` |
| `[domain]` | `nx`, `ny`, `nz` | integer | *required (ideal)* | Grid dimensions in mass-point coordinates | `e_we - 1`, `e_sn - 1`, `e_vert - 1` |
| `[domain]` | `dx`, `dy` | double | *required (ideal)* | Horizontal grid spacing in meters | `dx`, `dy` |
| `[domain]` | `ztop` | double | *required (ideal)* | Model top elevation in meters | `ztop` |
| `[domain]` | `p_top` | double | Sounding $p(z_{top})$ | Pressure at top boundary in Pa | `p_top_requested` |
| `[domain]` | `bc_x`, `bc_y` | string | `"periodic"` | Lateral boundary condition (`periodic`, `symmetric`, `specified`, `open`); `specified` on both axes, or on y with `bc_x = periodic` (WRF's channel): WRF's `specified` holds on all four sides, one specified axis otherwise is an error | `periodic_x`, `symmetric_xs`, `open_xs`/`open_xe`, etc. |
| `[domain]` | `eta` | string | `"uniform_z"` | Vertical coordinate distribution (`uniform_z`, `uniform_eta`, `list`) | `eta_levels` |
| `[domain]` | `eta_levels` | float list | `[]` | Explicit comma-separated list of full $\eta$ levels | `eta_levels` |
| `[domain]` | `map_factor` | double | `1.0` | Constant horizontal map projection scale factor | Map scale factor ($m$) |
| `[domain]` | `f0`, `e0` | double | `0.0` | Coriolis parameters $f$ and $e$ in $s^{-1}$ ($f$-plane) | Coriolis parameters |
| `[case]` | `sounding_file` | string | `"input_sounding"` | WRF `input_sounding` of an `em_*` case | `input_sounding` |
| `[case]` | `hm` | double | `100.0` | Hill height in m (`em_hill2d_x`; WRF hard-codes 100) | `hm` |
| `[case]` | `xa` | double | `5.0` | Hill half-width in grid points (`em_hill2d_x`; WRF hard-codes 5) | `xa` |
| `[time]` | `dt` | double | *required* | Large time step in seconds ($\Delta t$); a real-data run on one domain without it takes the wrfinput's `DT`, a nested run without it is refused (a nest's step is domain 1's over `parent_time_step_ratio`; adaptive runs: the starting step) | `time_step` |
| `[time]` | `time_step_sound` | integer | `0` (auto) | Acoustic small steps per RK stage (0 = auto-computed CFL rule) | `time_step_sound` |
| `[time]` | `adaptive` | bool | `false` | Adaptive time step (real-data, one domain or one two-way nest with `adaptation_domain = 1`, the nest not over a lateral boundary time; `dt` is then replaced by the starting step). FP64: the step's 1/100 rounding is that of gfortran `-r8` (DOUBLE PRECISION 16 bytes: `dt*100` exact); a WRF whose DOUBLE PRECISION stays 8 bytes (`-r8 -fdefault-double-8`, Intel `-r8`) rounds a tie such as 3.105 s the other way (about 1 % of the steps), so its adaptive runs separate from CPPWRF's | `use_adaptive_time_step` |
| `[time]` | `target_cfl`, `target_hcfl`, `max_step_increase_pct` | double, double, integer | `1.2`, `0.84`, `5` | Adaptive step: target vertical / horizontal CFL and the largest increase per step | same names (`&domains`) |
| `[time]` | `starting_time_step`, `max_time_step`, `min_time_step` (and `_den`) | integer | `-1` (4, 8, 3 × min(dx,dy)/1000 s) | Adaptive step limits in seconds (a fraction with `_den` > 0) | same names (`&domains`) |
| `[time]` | `step_to_output_time` | bool | `true` | Adaptive step: land on the history times | `step_to_output_time` |
| `[time]` | `history_interval_s`, `interval_seconds` | integer | `3600`, the wrfbdy interval | Adaptive step: the history interval (seconds) and the boundary interval it steps to (a value that differs from the wrfbdy file's is an error) | `history_interval*`, `interval_seconds` |
| `[dyn]` | `khdif`, `kvdif` | double | `0.0` | Constant horizontal/vertical eddy diffusion in $m^2/s$ | `khdif`, `kvdif` |
| `[dyn]` | `diff_opt` | integer | `0` | Diffusion option (0 = off, 1 = coordinate-surface diffusion, 2 = physical-space diffusion) | `diff_opt` |
| `[dyn]` | `km_opt` | integer | `1` | Eddy viscosity closure (1 = constant, 2 = 1.5-order TKE, 3 = 3D Smagorinsky, 4 = 2D Smagorinsky, 5 = SMS-3DTKE) | `km_opt` |
| `[dyn]` | `c_s`, `c_k` | double | `0.25`, `0.15` | Smagorinsky and TKE closure constants | `c_s`, `c_k` |
| `[dyn]` | `mix_isotropic` | integer | `0` | Isotropic mixing length flag (0 = anisotropic, 1 = isotropic) | `mix_isotropic` |
| `[dyn]` | `mix_upper_bound` | double | `0.1` | Upper bound on eddy diffusivity Courant number | `mix_upper_bound` |
| `[dyn]` | `mix_full_fields` | boolean | `false` | Apply diffusion to full fields instead of perturbation fields | `mix_full_fields` |
| `[dyn]` | `tke_drag_coefficient`, `tke_heat_flux`, `tke_upper_bound` | double | `0.0`, `0.0`, `1000.0` | Surface drag, heat flux, and upper bound for prognostic TKE (`km_opt = 2`) | `tke_drag_coefficient`, `tke_heat_flux`, `tke_upper_bound` |
| `[dyn]` | `moist_mix2_off`, `scalar_mix2_off`, `tke_mix2_off` | boolean | `false` | Disable 2nd-order diffusion on moisture, scalars, or TKE | `moist_mix2_off`, `scalar_mix2_off`, `tke_mix2_off` |
| `[dyn]` | `moist_mix6_off`, `scalar_mix6_off`, `tke_mix6_off` | boolean | `false` | Disable 6th-order diffusion on moisture, scalars, or TKE | `moist_mix6_off`, `scalar_mix6_off`, `tke_mix6_off` |
| `[dyn]` | `diff_6th_opt` | integer | `0` | 6th-order spatial diffusion (0 = off, 1 = standard, 2 = monotonic) | `diff_6th_opt` |
| `[dyn]` | `diff_6th_factor` | double | `0.12` | 6th-order numerical diffusion coefficient | `diff_6th_factor` |
| `[dyn]` | `pr_inv` | double | `3.0` | Inverse turbulent Prandtl number ($Pr^{-1} = K_\theta / K_m$) | $1 / \text{prandtl}$ |
| `[dyn]` | `top_lid` | boolean | `false` | Rigid lid at top boundary (extrapolates $p'$) | `top_lid` |
| `[dyn]` | `h_adv_order` | integer | `5` | Horizontal advection order (5 = upwind, 6 = centered) | `h_mom_adv_order` |
| `[dyn]` | `v_adv_order` | integer | `3` | Vertical advection order (3 = upwind, 4 = centered) | `v_mom_adv_order` |
| `[dyn]` | `w_damping` | integer | `0` | Vertical velocity damping where $w$-CFL > 1 (0 = off, 1 = on) | `w_damping` |
| `[dyn]` | `w_crit_cfl` | double | `1.0` | Critical Courant number threshold for $w$-damping | `w_crit_cfl` |
| `[dyn]` | `zadvect_implicit` | integer | `0` | Implicit-explicit vertical advection (IEVA) on the last RK stage (1 = on; $w$-damping then starts at `w_crit_cfl`) | `zadvect_implicit` |
| `[dyn]` | `damp_opt` | integer | `0` | Upper damping layer (0 = off, 1 = diffusive layer, 2 = Rayleigh relaxation, 3 = implicit Rayleigh damping of $w$) | `damp_opt` |
| `[dyn]` | `zdamp` | double | `5000.0` | Depth of upper Rayleigh damping sponge layer in meters | `zdamp` |
| `[dyn]` | `dampcoef` | double | `0.2` | Rayleigh damping coefficient ($s^{-1}$) | `dampcoef` |
| `[dyn]` | `moist_adv_opt` | integer | `1` | Moisture advection scheme (0 = standard, 1 = positive-definite, 2 = monotonic, 3 = WENO, 4 = positive-definite WENO) | `moist_adv_opt` |
| `[dyn]` | `scalar_adv_opt`, `tke_adv_opt` | integer | `1` | Scalar and TKE advection scheme (as `moist_adv_opt`) | `scalar_adv_opt`, `tke_adv_opt` |
| `[dyn]` | `momentum_adv_opt` | integer | `1` | Momentum advection (1 = standard, 3 = WENO on the last RK stage) | `momentum_adv_opt` |
| `[dyn]` | `hybrid_opt`, `etac`, `hypsometric_opt` | int/double | `0`/`2`, `0.2`, `1`/`2` | Hybrid vertical coordinate option, transition $\eta_c$, and hypsometric integration option | `hybrid_opt`, `etac`, `hypsometric_opt` |
| `[dyn]` | `epssm` | double | `0.1` | Acoustic small-step forward-centering factor | `epssm` |
| `[dyn]` | `smdiv`, `emdiv` | double | `0.1`, `0.01` | Acoustic divergence and external mode filters | `smdiv`, `emdiv` |
| `[moist]` | `species` | string list | `""` | Comma-separated list of active water species (`qv,qc,qr,qi,qs,qg`) | WRF moisture array |
| `[phys]` | `mp_physics` | integer | `0` | Microphysics scheme (0 = off, 1 = Kessler, 2 = Purdue Lin: real data, `[moist] species` `qv,qc,qr,qi,qs,qg`; 3 = WSM3: real data, `[moist] species` `qv,qc,qr`; 4 = WSM5: real data, `[moist] species` `qv,qc,qr,qi,qs`; 6 = WSM6, 7 = Goddard 4-ice: FP64, real data, one domain; 8 = Thompson, 10 = Morrison two-moment: real data, `[moist] species` `qv,qc,qr,qi,qs,qg,qni,qns,qnr,qng`; 28 = aerosol-aware Thompson: real data, one domain or two-way nests, `[moist] species` with `qnc,qnwfa,qnifa,qnbca`, `CCN_ACTIVATE.BIN` in `table_dir`; 50 / 51 = P3 with one ice category: real data, one domain or two-way nests (51 on nests in FP64 only), `[moist] species` `qv,qc,qr,qi,qni,qnr,qir,qib` (51: `qv,qc,qr,qi,qnc,qni,qnr,qir,qib`), `p3_lookupTable_1.dat-v5.4_2momI` in `table_dir`; 14 / 16 = WDM5 / WDM6: real data, one domain or two-way nests, `[moist] species` `qv,qc,qr,qi,qs,qnn,qnc,qnr` / `qv,qc,qr,qi,qs,qg,qnn,qnc,qnr`; 18 = NSSL 2-moment: real data, one domain or two-way nests, `[moist] species` `qv,qc,qr,qi,qs,qg,qh,qndrop,qnr,qni,qns,qng,qnh,qnn,qvolg,qvolh`; 5 = Ferrier-Aligo: real data, one domain or max_dom = 2, `[moist] species` `qv,qc,qr,qi,qt` (qt: the advected total condensate, WRF's CWM), `ETAMPNEW_DATA.expanded_rain` in `table_dir`) | `mp_physics` |
| `[phys]` | `morr_rimed_ice` | integer | `1` | mp_physics = 10: 1 = hail, 0 = graupel as the rimed ice (WRF: any value other than 1 means graupel) | `morr_rimed_ice` |
| `[phys]` | `hail_opt`, `use_mp_re` | integer | `0`, `1` | WSM6 / WDM6 graupel/hail switch (0/1) and microphysics effective radii coupling to RRTMG (0/1) | `hail_opt`, `use_mp_re` |
| `[phys]` | `ccn_conc` | float | `1.0e8` | WDM5 / WDM6: the CCN number (m-3) of the start (when the input has no QNCCN), of the first step and of the inflow boundaries | `ccn_conc` |
| `[phys]` | `do_radar_ref` | integer | `0` | Set to `1` for 10-cm radar reflectivity REFL_10CM (dBZ) in the history: WSM6, Thompson (8, 28) and Goddard 4-ice (7) at the steps that end on a history time (as WRF's diag_flag), 0 with other microphysics; not in restart files (0 after a restart until the next history time) | `do_radar_ref` |
| `[phys]` | `mp_tend_lim` | double | `10.0` | Heating rate limiter for microphysics ($K/s$) | `mp_tend_lim` |
| `[phys]` | `wif_input_opt` | integer | `0` | mp_physics = 28: 0 and 1 run alike (real.exe needs 1), 2 (black-carbon aerosols) is an error | `wif_input_opt` |
| `[phys]` | `force_read_thompson` | bool | `false` | Thompson: `qr_acr_qg_V4.dat`, `qr_acr_qsV2.dat` and `freezeH2O.dat` must be in `table_dir` (else an error, as WRF stops) instead of being computed | `force_read_thompson` |
| `[phys]` | `sf_sfclay_physics` | integer | `0` | Surface layer formulation (0 = off, 1 = Revised MM5 / sfclayrev, 2 = Eta / MYJ, 4 = QNSE with the QNSE PBL, 5 = MYNN, 7 = Pleim-Xiu with ACM2 and Noah or Pleim-Xiu LSM) | `sf_sfclay_physics` |
| `[phys]` | `isfflx`, `kim_tofd`, `tofd_factor` | int/bool/double | `1`, `false`, `0.003` | Surface heat/moisture flux switch and turbulent orographic form drag options | `isfflx`, `kim_tofd`, `tofd_factor` |
| `[phys]` | `sf_surface_physics`, `num_soil_layers`, `rdmaxalb`, `usemonalb`, `rdlai2d` | int/bool | `0`, `-1` (automatic), `true`, `false`, `false` | Land surface model (0 = off, 1 = 5-layer thermal diffusion (slab; not with `fractional_seaice = 1`), 2 = Unified Noah, 3 = RUC, 4 = Noah-MP v5.1.2; with nests: FP64 against WRF with the Registry fix of its integer fields' nest interpolation, FP32 against stock WRF real\*4 with `opt_crop` = `opt_irr` = 0; 7 = Pleim-Xiu (one domain)), soil layers (5 with the LSM off or the slab, 4 for Noah and Noah-MP, 6 for RUC unless 9 is requested, 2 for Pleim-Xiu), snow albedo source, background albedo from wrfinput `ALBBCK` instead of LANDUSE.TBL / VEGPARM.TBL (snow-covered points start with `SNOALB`), Noah LAI from wrfinput `LAI` instead of VEGPARM.TBL | `sf_surface_physics`, `num_soil_layers`, `rdmaxalb`, `usemonalb`, `rdlai2d` |
| `[phys]` | `dveg`, `opt_*`, `soiltstep` | int/double | WRF defaults | Noah-MP sub-options when `sf_surface_physics = 4`, WRF's defaults first: `dveg` 4 (1-9), `opt_crs` 1 (2), `opt_btr` 1 (2, 3), `opt_runsrf` / `opt_runsub` 3 (1, 2, 4, 6, 7), `opt_sfc` 1 (2), `opt_frz` 1 (2), `opt_inf` 1 (2), `opt_rad` 3 (1, 2), `opt_alb` 2 (1), `opt_snf` 1 (2-5), `opt_tbot` 2 (1), `opt_stc` 1 (2, 3), `opt_gla` 1 (2), `opt_rsf` 1 (2-4), `opt_tksno` 1 (2-5), `opt_compact` 2 (1), `opt_scf` 1 (2), `opt_wetland` 0 (1), `soiltstep` 0.0 (>= 0); `opt_soil` 1, `opt_pedo` 1, `opt_crop` 0, `opt_irr` 0, `opt_irrm` 0, `opt_infdv` 0, `opt_tdrn` 0 only | `&noah_mp` options |
| `[phys]` | `pxlsm_smois_init`, `pxlsm_modis_veg` | integer | `1`, `0` | Pleim-Xiu LSM (`sf_surface_physics = 7`): 1 sets both soil layers' moisture from MAVAIL on the first step (0: the input's), 1 takes LAI and VEGFRA from the input instead of the PX land-use tables | `pxlsm_smois_init`, `pxlsm_modis_veg` |
| `[fdda]` | `pxlsm_soil_nudge` | integer | `0` | Pleim-Xiu soil nudging: 0 only (1 is refused) | `pxlsm_soil_nudge` |
| `[phys]` | `ifsnow` | integer | `1` | Slab (`sf_surface_physics = 1`): 1 limits the skin and top soil temperatures under snow to 273.16 K, 0 does not | `ifsnow` |
| `[phys]` | `opt_thcnd` | integer | `1` | Noah soil thermal conductivity (1 = Peters-Lidard, 2 = McCumber-Pielke for soil types 3 and 4) | `opt_thcnd` |
| `[phys]` | `bl_pbl_physics`, `bldt`, `ysu_topdown_pblmix` | int/double | `0`, `0.0`, `1` | Planetary boundary layer scheme (0 = off, 1 = YSU with surface layer 1, 2 = MYJ with surface layer 2, 5 = MYNN-EDMF with surface layer 1, 2 or 5; MYNN not with `fractional_seaice = 1`; 7 = ACM2 with surface layer 1 or 7, needs qc and qi; 8 = BouLac with surface layer 1 or 2; 4 = QNSE with surface layer 4; 11 = Shin-Hong with surface layer 1), call interval (min), YSU top-down mixing | `bl_pbl_physics`, `bldt`, `ysu_topdown_pblmix` |
| `[phys]` | `shinhong_nonlocal_flux`, `shinhong_scu_mixing`, `shinhong_ke_dissipation` | bool | `true`, `false`, `false` | Shin-Hong options (`bl_pbl_physics = 11`): the SH15 nonlocal heat flux (`false`: YSU's counter-gradient form), the stratocumulus top-down mixing (not with the nonlocal flux), the heating by the dissipated kinetic energy | same names |
| `[phys]` | `mfshconv` | integer | `1` | QNSE's EDKF mass-flux shallow convection (1, WRF's default, module_bl_mfshconvpbl.F before QNSEPBL; 0 = off); ignored for the other PBL schemes, as WRF's check_a_mundo | `mfshconv` |
| `[phys]` | `bl_mynn_tkeadvect`, `bl_mynn_cloudpdf`, `bl_mynn_mixlength`, `bl_mynn_closure`, `bl_mynn_edmf`, `bl_mynn_edmf_mom`, `bl_mynn_edmf_tke`, `bl_mynn_cloudmix`, `bl_mynn_mixqt`, `bl_mynn_ess`, `bl_mynn_mixscalars`, `bl_mynn_output`, `tke_budget` | bool/int/double | WRF defaults (`false`, `2`, `1`, `2.6`, `1`, `1`, `0`, `1`, `0`, `1`, `0`, `0`, `0`) | MYNN-EDMF options (`bl_pbl_physics = 5`): advected QKE, subgrid cloud PDF (`-2..2`), mixing length (`0..2`), closure level (`2.5`, `2.6`, `3.0`), mass flux (`0, 1`), momentum / TKE transport by the plumes, cloud water / ice mixing, total-water mixing, mixing-length form, WRF's unconnected scalar mixing, EDMF_\* output and TKE budget fields (`0, 1`); one value for all domains | same names |
| `[phys]` | `sf_mynn_sfcflux_land`, `sf_mynn_sfcflux_water` | integer | `0`, `1` | MYNN surface layer (`sf_sfclay_physics = 5`) roughness / thermal roughness forms over land (`0..3`) and water (`0..4`) | same names |
| `[phys]` | `grav_settling` | integer | `0` | Fog water deposition (1: settling velocity from qc, 2: Katata et al. by land-use class; USGS or MODIFIED_IGBP_MODIS_NOAH land use, needs qc, a PBL scheme and a surface layer) | `grav_settling` |
| `[phys]` | `cu_physics`, `cudt`, `ishallow`, `clos_choice`, `kfeta_trigger`, `convtrans_avglen_m` | int/double | `0`, `0.0`, `0`, `0`, `1`, `30.0` | Cumulus parameterization (0 = off, 1 = KF, 2 = BMJ, 3 = Grell-Freitas, 5 = Grell-3D, 6 = Tiedtke, 11 = multi-scale KF, 16 = New Tiedtke), call interval, shallow convection, closure, trigger | `cu_physics`, `cudt`, `ishallow`, `clos_choice`, `kfeta_trigger`, `convtrans_avglen_m` |
| `[phys]` | `ra_lw_physics`, `ra_sw_physics` | integer | `0` | Longwave and shortwave radiation schemes (0 = off, 4 = RRTMG; `ra_lw_physics = 1`: RRTM longwave, `ra_sw_physics = 1`: Dudhia shortwave; RRTM and Dudhia pair with each other or with RRTMG) | `ra_lw_physics`, `ra_sw_physics` |
| `[phys]` | `swrad_scat` | double | `1.0` | Dudhia clear-sky scattering factor (CSSCA = swrad_scat * 1e-5) | `swrad_scat` |
| `[phys]` | `radt`, `icloud`, `cldovrlp`, `idcor`, `o3input`, `ghg_input`, `aer_opt` | int/double | `0.0`, `1`, `2`, `0`, `2`, `1`, `0` | Radiation call interval (min), cloud fraction, cloud overlap (`0..5`; 0 = clear sky only, the McICA clouds are left out), decorrelation, ozone (`0, 2`), GHG (`0, 1`), aerosols (`0-3`; 2: also `aer_type`, `aer_aod550_opt`, `aer_angexp_opt`, `aer_ssa_opt`, `aer_asy_opt`, `aer_*_val`) | `radt`, `icloud`, `cldovrlp`, `idcor`, `o3input`, `ghg_input`, `aer_opt` |
| `[phys]` | `topo_wind`, `slope_rad`, `topo_shading`, `shadlen` | int/double | `0`, `0`, `0`, `25000.` | YSU topographic wind correction (1: Jimenez-Dudhia from VAR_SSO, 2: from VAR), slope-dependent surface shortwave, terrain shadows and their search length (m); real data, fixed time step, one domain in FP32 or FP64, also two-way nests in FP64 with the same values on every domain | `topo_wind`, `slope_rad`, `topo_shading`, `shadlen` |
| `[phys]` | `cu_rad_feedback` | bool | `false` | Cumulus clouds in the radiation (WRF's icloud_cu): Kain-Fritsch's `CLDFRA_DP` + `CLDFRA_SH` over the resolved cloud fraction and `QC_CU` / `QI_CU` times that fraction, Grell-Freitas' averaged `QC_CU` / `QI_CU` added to qc / qi before `cal_cldfra1`; no effect with Tiedtke / New Tiedtke; per domain (`[d0N] phys_cu_rad_feedback`) | `cu_rad_feedback` |
| `[phys]` | `cugd_avedx` | int | `1` | Grell-3D (cu_physics = 5): 1, or 3 for G3DRV's high-resolution branch (the forcing averaged over 3 x 3 columns, the subsidence spread to the neighbours, sub_spread 1/8) | `cugd_avedx` |
| `[phys]` | `bmj_rad_feedback` | bool | `false` | BMJ (cu_physics = 2): its convective cloud fraction `CCLDFRA` and condensates `QCCONV` / `QICONV` (`CONVCLD`; module_cu_bmj.F BMJDRV), added to the radiation's qc / qi and combined with `CLDFRA` (module_radiation_driver.F); per domain (`[d0N] phys_bmj_rad_feedback`) | `bmj_rad_feedback` |
| `[phys]` | `bucket_mm`, `bucket_j`, `prec_acc_dt`, `prec_acc_opt` | double/bool | `-1`, `-1`, `0`, `prec_acc_dt > 0` | WRF's accumulation buckets and precipitation windows (diagnostic_output_calc; with the column physics): at each step that starts at a whole hour of the run, `RAINC` / `RAINNC` above `bucket_mm` lose `bucket_mm` and count `I_RAINC` / `I_RAINNC`; with `bucket_mm > 0` and `bucket_j > 0` the radiation accumulations `ACSWUPT` ... `ACLWDNBC` likewise (`I_ACSWUPT` ...); `PREC_ACC_C`, `PREC_ACC_NC`, `SNOW_ACC_NC` over `prec_acc_dt` minutes (per domain: `[d0N] phys_prec_acc_dt`); `prec_acc_opt`: the PREC_ACC fields on every domain (some domain's `prec_acc_dt > 0`) | `bucket_mm`, `bucket_J`, `prec_acc_dt` |
| `[phys]` | `output_diagnostics`, `auxhist3_interval` | int | `0`, `0` | WRF's climate diagnostics (clwrf_output_calc; with the column physics): over windows of `auxhist3_interval` minutes (per domain: `[d0N] phys_auxhist3_interval`) the minima, maxima, times of the extremes, means and standard deviations of T2, Q2, SKINTEMP, U10 / V10 (wind speed), RAINCV and RAINNCV (`T2MIN` ... `RAINNCVSTD`, restart fields) | `output_diagnostics`, `auxhist3_interval` |
| `[phys]` | `table_dir` | string | `real.dir` | Path to directory containing physics tables (`LANDUSE.TBL`, `NoahmpTable.TBL`, etc.) | WRF run directory |
| `[output]` | `dir` | string | `"out/<case>"` | Directory for simulation output files | Output path |
| `[output]` | `format` | string | `"native"` | Output data format (`native`, `wrfout`, `both`) | `io_form_history` |
| `[output]` | `diag_interval` | integer | `10` | Frequency (in steps) for writing rows to `diag.csv` | Diagnostic interval |
| `[output]` | `out_interval` | integer | `nsteps` | Frequency (in steps) for writing field snapshots | `history_interval` |
| `[output]` | `history_alarm_s` (nests: `[d0N] history_alarm_s`) | integer | `0` | History interval in seconds when it is not a multiple of the time step: frames at the first step at or past each multiple, as WRF's alarm; replaces `out_interval` for the frames (0: `out_interval`) | `history_interval*` |
| `[output]` | `auxhist3` | bool | `false` | WRF's auxhist3 files (`auxhist3_outname`, default `auxhist3_d<domain>_<date>`; `frames_per_auxhist3`) with the `output_diagnostics` fields every `phys.auxhist3_interval` minutes; needs `format = wrfout` or `both` | `io_form_auxhist3 = 2` |
| `[restart]` | `interval` | double | `0.0` | Restart snapshot write frequency in seconds (0 = disabled) | `restart_interval` |
| `[restart]` | `end` | double | `0.0` | No restart files after this time in seconds (0 = no end) | - |
| `[restart]` | `native` | bool | `true` | Also write CPPWRF's own `restart_<step>.nc` files next to the WRF `wrfrst` files (`cppwrf-wrf` sets false) | - |
| `[diags]` | `p_lev_diags`, `press_levels`, `use_tot_or_hyd_p`, `extrap_below_grnd`, `p_lev_missing` | int / list / int / int / double | `0`, -, `2`, `1`, `-999` | WRF's pressure-level diagnostics (module_diag_pld.F): P_PL, U_PL, V_PL, T_PL, RH_PL, GHT_PL, S_PL, TD_PL, Q_PL at `press_levels` (Pa) on the auxhist23 stream (with `output.auxhist23`); the namelist's `p_lev_diags` and `num_press_levels` must agree | `&diags` options of the same names |
| `[dfi]` | `opt`, `nfilter`, `cutoff_seconds`, `bckstop`, `fwdstop` | int / int / int / date / date | `0`, `7`, `3600`, -, - | Digital filter initialisation before the forecast (WRF's wrf_dfi, share/dfi.F): 2 DDFI (adiabatic backward integration to `bckstop`, filtered forward from there), 3 TDFI (the backward integration filtered too, forward from half its window); dates `YYYY-MM-DD_HH:MM:SS`. FP64 only. On a restart no filtering runs (`opt` only names the restart files' DFI fields) | `&dfi_control` (`dfi_opt`, `dfi_nfilter`, `dfi_cutoff_seconds`, `dfi_bckstop_*`, `dfi_fwdstop_*`), `moist_adv_dfi_opt` |
| `[diags]` | `z_lev_diags`, `z_levels`, `z_lev_missing` | int / list / double | `0`, -, `-999` | WRF's height-level diagnostics (module_diag_zld.F): Z_ZL, U_ZL ... P_ZL at `z_levels` (m above sea level; below 1: \|z\| above the ground) on the auxhist22 stream (with `output.auxhist22`) | `&diags` options of the same names |
| `[output]` | `auxhist22`, `auxhist23`, `auxhist22_interval`, `auxhist23_interval` | bool / int | `false`, `0` | The auxhist22 / auxhist23 files (`auxhistN_outname`, `frames_per_auxhistN` from the namelist; its variables: the Registry's and iofields_filename's `+:h:N:`) every interval minutes from the start (a nest: `[d0N] auxhistN_interval` when it differs), with `diags.z_lev_diags` / `diags.p_lev_diags`; need `format = wrfout` or `both` | `io_form_auxhistN = 2`, `auxhistN_interval` |
| `[output]` | `wrf_dir` | string | `output.dir` (per domain) | Directory of the WRF files (wrfout, wrfrst, auxhist3) of every domain; `cppwrf-wrf` sets the run directory | the run directory |
| `[output]` | `adjust_output_times` | bool | the namelist's | The `Times` of the wrfout frames and the file names of the wrfout / auxhist files are the start of the run (of the resumed run) plus the whole output intervals since then, as WRF's `adjust_io_timestr`; `XTIME` and the fields are the model time's | `adjust_output_times` |
| `[output]` | `write_queue_mb` | integer | `1024` | The WRF-format files (wrfout, auxhist3, wrfrst) are written by a writer thread while the model steps on: the values of a record are copied from the model's fields first, then its NetCDF calls run in the background. At most this many MB of records (their values and precompressed chunks) wait; a new record waits for room (one record always goes). `0`: written in the model's thread, as before. The files are byte-identical either way; a writer error stops the run at the next step (or at the end) with the same message. A decomposed run (`run.tiles`, MPI ranks) writes in the model's thread ([PERF.md](PERF.md#netcdf-output-off-the-models-thread-measured-rtx-2060)). One value for the whole run: a nest or ensemble member with another value is refused | - |
| `[output]` | `wrf_timing` | bool | `false` | Print WRF's `Timing for main` / `Timing for Writing` lines (the rsl logs of `cppwrf-wrf`) | - |
| `[tracers]` | `names` | string list | `""` | Comma-separated names of passive scalar tracers | Tracer variables |
| `[domains]` | `max_dom`, `feedback`, `smooth_option`, `blend_width`, `spec_bdy_width` | integer | `1`, `1`, `2`, `5`, `5` | Multi-domain nesting count, two-way feedback (`0, 1`), feedback smoother (`0..2`), terrain blending and boundary widths. The nest input variable `SAVE_TOPO_FROM_REAL` enables terrain blending when 1 (0 if absent) | `&domains` / `&bdy_control` |
| `[domains]` | `num_moves`, `move_id`, `move_interval`, `move_cd_x`, `move_cd_y` | integer, comma lists | `0`, `0`, `999999999`, `0`, `0` | Prescribed nest moves (section 6): the count, and per move the domain, the time in minutes from the run's start and the move in parent cells (-1, 0, 1) | `&domains` |
| `[d02]`..`[d0N]` | `corral_dist` | integer | `8` | Parent cells a moving nest keeps from domain 1's edge (>= 1) | `&domains corral_dist` |
| `[domains]` | `vortex_following` | bool | `false` | Vortex-following nests (section 6): WRF built with configure nesting 3 | `wrf2cppwrf.py --vortex-following` |
| `[domains]` | `track_level` | integer | `50000` | Pressure (Pa) of the height whose minimum the vortex search follows | `&domains track_level` |
| `[d02]`..`[d0N]` | `vortex_interval`, `max_vortex_speed`, `time_to_move` | integer, integer, number | `15`, `40`, `0` | Minutes between vortex searches; the largest vortex speed (m/s) setting the search box; minutes before the first move | `&domains` |
| `[d02]`..`[d0N]` | `wrfinput`, `dt`, `out_interval`, `diag_interval`, `parent_id`, `i_parent_start`, `j_parent_start`, `parent_grid_ratio`, `parent_time_step_ratio` | string/int/double | *per-domain* | Child domain input file, timestep, output intervals, parent link, and per-domain dynamics overrides | `&domains` / `&time_control` / `&dynamics` |

---

## 9. Outputs & Data Formats

### Native Format
When `output.format = native` (or `both`), CPPWRF writes raw binary dumps:

1. **`run.json`:** Comprehensive simulation metadata containing grid parameters, vertical levels, physical constants, execution precision, and resolved configuration keys.
2. **`diag.csv`:** Tabular time-series diagnostics recorded every `output.diag_interval` steps. Columns include:
   - `step`: Time step index
   - `time`: Elapsed simulation seconds
   - `max_abs_u`, `max_abs_v`, `max_abs_w`: Peak velocity magnitudes ($m/s$)
   - `min_th_pert`, `max_th_pert`: Extrema of potential temperature perturbation $\theta'$ ($K$)
   - `dry_mass`, `theta_mass`: Total domain mass integrals
   - `total_energy`: Total dry energy
   - `wall_s`: Cumulative wall clock execution time

3. **`snap_<step>.bin` and `snap_<step>.json`:** Multi-field binary array dumps with companion JSON headers detailing variable offsets, shapes, and IEEE precision.

### WRF NetCDF Output
When `output.format = wrfout` (or `both`), CPPWRF writes `wrfout_d0N_<YYYY-MM-DD_HH:MM:SS>` files as
WRF v4.8.0 writes them: the history stream of the WRF I/O schema (`data/wrf_schema/wrf-4.8.0.tsv`) for
the run's options (package conditions, `iofields_filename`, `frames_per_outfile`), with WRF's
variables, dimensions, attributes and global attributes in WRF's order. The options come from the WRF
`namelist.input` next to the wrfinput file, or from `output.wrf_namelist`. In CPU FP64 builds the
files are identical to WRF real\*8's (`tests/verify/run_wrf_files_test.sh`, ctest `wrf_files_vs_wrf`), but for
RQCBLTEN / RQIBLTEN in runs without cloud water / ice, which WRF leaves uninitialised.

The suite's stream cases check file names, records, metadata and values at zero tolerance. They distinguish signed zeros and accept any NaN
against another NaN. They omit TITLE and CPPWRF_UNVERIFIED_OPTIONS. P03XQW and P03YQ also omit NTASKS_X/Y
on history. Restart checks have exceptions for missing-species PBL tendencies and LH with ISFFLX=0.
Physics combination tables do not establish which fields, masks, windows or restart alarms were compared.

File names follow WRF's `history_outname` and `rst_outname` (default `wrfout_d<domain>_<date>` and
`wrfrst_d<domain>_<date>`; `<domain>`, `<date>`, `<year>`, `<month>`, `<day>` and `<hour>` are replaced
as WRF's construct_filename2a does). The files are written to `output.dir`, so the translator rejects a
name with a directory part. With `frames_per_outfile`, a new file starts every that many frames, as in
WRF. CPPWRF writes NetCDF (`io_form_history = 2` and `io_form_restart = 2`); other io_forms (e.g.
11, parallel NetCDF) are errors; `use_netcdf_classic = .true.` writes NetCDF classic files, as in WRF. WRF writes no auxiliary history or input streams by default (every
`io_form_auxhistN` / `io_form_auxinputN` is 0). The auxhist3 stream of `output_diagnostics = 1` is written
(`io_form_auxhist3 = 2`, `auxhist3_outname`, `frames_per_auxhist3`).
Height diagnostics use auxhist22 and pressure diagnostics use auxhist23 (verified in FP64, also on two-way nests, and in FP32 on one domain). Any other auxiliary history stream
(`io_form_auxhistN = 2` with an interval) and history windows (`history_begin` / `history_end`) are unverified: they stop
unless `cppwrf.allow_unverified` is set, and are then written at WRF's alarm times. CPPWRF refuses these windows and
general auxiliary files with a digital filter start, multiple tiles or ranks, or moving nests. For fixed-step
WRF output a restart also excludes history intervals shorter than a step, and on nests intervals between steps.
Use distinct file templates for each stream. CPPWRF rejects possible overlaps after domain and date substitution. An auxiliary input alarm without a file
(`io_form_auxinputN = 0`) reads nothing, as in WRF. Other stream options (auxinput streams other than fine_input_stream's auxinput2, sst_update's wrflowinp, auxinput4, grid_sfdda's wrfsfdda, auxinput9, and grid_fdda's wrffdda, auxinput10) are
errors when they change what wrf.exe reads or writes. ndown.exe (one-way
nesting from a parent run's wrfout) is `src/init_real/cppwrf_ndown` (section Offline One-Way Nesting).

### Offline One-Way Nesting (ndown)

`cppwrf_ndown` is WRF's ndown.exe (main/ndown_em.F), the step between the coarse and the fine run of WRF's
`test/em_real/run_1way.csh` (namelist.input.ndown_1, _2, _3). In the run directory it reads `namelist.input` (the
ndown namelist: `max_dom = 2`, `io_form_auxinput2 = 2`, `interval_seconds` = the coarse run's history interval,
domain 1's start and end dates), the coarse run's history `wrfout*d01*` (one frame every `interval_seconds`) and
the nest's static input `wrfndi_d02` (real.exe's `wrfinput_d02` of the nest, renamed); it writes `wrfinput_d02` and
`wrfbdy_d02`, which the fine run reads as `wrfinput_d01` / `wrfbdy_d01` (namelist.input.ndown_3: the nest's grid as
domain 1).

    cppwrf_ndown [--namelist FILE] [--dir RUN_DIR] [--out-dir OUT_DIR] [--precision double|float] [--schema FILE]

`--precision` is WRF's REAL (double for the -r8 build). Both files are identical to WRF 4.8.0's at tolerance 0 in
every variable's stored values, the variables, dimensions, types and attributes (all but the global TITLE, which
names the program), real\*8 and real\*4 (the NetCDF contents are compared, not the files' bytes; ctest `ndown_vs_wrf` on WRF's run_1way workflow on N3's domains; the fine run on them is suite case
NDF). The verified configuration is that of those references: `parent_grid_ratio = 3`, `hypsometric_opt = 2`,
`use_theta_m = 1`, `hybrid_opt = 2`, `spec_bdy_width = 5`, `blend_width = 5`, `fractional_seaice = 0` and on both
domains `mp_physics = 6`, `cu_physics = 1`, `bl_pbl_physics = 1`, `sf_sfclay_physics = 1`, `sf_surface_physics = 2`
(Noah), `ra_lw_physics = ra_sw_physics = 4`, no lake and no urban model. Any other value of these is unverified:
cppwrf_ndown stops naming it, and runs with one warning per value when namelist.input has
`&cppwrf allow_unverified = .true. /` (ctest `ndown_guard`); it then marks `wrfinput_d02` and `wrfbdy_d02`
(`CPPWRF_UNVERIFIED_OPTIONS`, `ndown:<option>=<value>:unverified`). MODIS land use with lakes
(`MMINLU = "MODIFIED_IGBP_MODIS_NOAH"`, 21 categories) in both the coarse history and `wrfndi_d02` is required. The
`DT` attribute of both files is the nest's step as WRF's set_timekeeping computes it
(`(time_step + time_step_fract_num / time_step_fract_den) / parent_time_step_ratio`). An `iofields_filename` is read
as WRF's modify_io_masks reads it (WRF's stop on a warning without `ignore_iofields_warning` included); one that
changes domain 1's history stream `h:0` or the nest's input streams `i:0` / `i:2` is refused, other streams do not
reach ndown's files. Also refused: `io_form_history`, `io_form_input`, `io_form_boundary` or `io_form_auxinput2`
other than 2 (NetCDF), `time_step_fract_den` <= 0, `vert_refine_fact` other than 1 (vertical
refinement), `vert_refine_method`, chemistry and tracers, a nest whose levels differ from the coarse run's, a nest
within two coarse cells of the coarse grid's edge, land use from LANDUSEF / SOILCTOP only (land_percentages), the
fields WRF interpolates with interp_mask_land_field (urban canopy, Noah mosaic and Noah-MP state and accumulations)
and `use_baseparam_fr_nml`. WRF 4.8.0's -r8 ndown.exe itself stops at its first time (a debug message overflows its
256-character buffer); the real\*8 references use that build with the buffer enlarged (ndown_em.F recompiled; the
object code of its other routines compared and unchanged).

### Output Streams

| WRF stream | CPPWRF | Files |
|---|---|---|
| input (`wrfinput_d0N`, stream i:0) | read at the start of every domain | from real.exe or cppwrf_real |
| boundary (`wrfbdy_d01`) | read for domain 1 every `interval_seconds` | from real.exe or cppwrf_real |
| auxinput2 (`wrfinput_d0N`, stream i:2) | read at a nest's start with `fine_input_stream = 2` and `io_form_auxinput2 = 2`: the Registry i2 fields only, the atmosphere from the parent | from real.exe or cppwrf_real |
| auxinput4 (`wrflowinp_d0N`) | read with `sst_update = 1` every `auxinput4_interval` | from real.exe or cppwrf_real |
| auxinput9 (`wrfsfdda_d0N`) | read with `grid_sfdda = 1` at the start and every `sgfdda_interval_m` up to `sgfdda_end_h` | from OBSGRID (`sgfdda_inname`) |
| auxinput10 (`wrffdda_d0N`) | read with `grid_fdda = 1` or `2` at the start and every `gfdda_interval_m` up to `gfdda_end_h` | from real.exe or cppwrf_real (`gfdda_inname`) |
| observations (`OBS_DOMAIN<id>01`) | read with `obs_nudge_opt = 1` at the run's first step and every `obs_ionf` steps (times the nest ratios) until `fdda_end`, the reports up to `obs_twindo` hours ahead | from OBSGRID (little_r reports, `fdda.obs_file`) |
| history (h:0) | written every `history_interval` per domain | `wrfout_d0N_<date>` (`history_outname`, `frames_per_outfile`, `iofields_filename`) |
| restart (r) | written every `restart_interval` for every domain | `wrfrst_d0N_<date>` (`rst_outname`) and CPPWRF's `restart_<step>.nc` |
| auxhist3 (h:3) | written with `output_diagnostics = 1` every `auxhist3_interval` | `auxhist3_d0N_<date>` (`auxhist3_outname`, `frames_per_auxhist3`) |
| auxhist22 (h:22) | written with `z_lev_diags = 1` | `auxhist22_d0N_<date>` |
| auxhist23 (h:23) | written with `p_lev_diags = 1` | `auxhist23_d0N_<date>` |
| tslist | FP64 station time series and profiles | per-station output files |
| CPPWRF native | `output.format = native` or `both` | `run.json`, `diag.csv`, `snap_<step>.bin` / `.json` |

In a nested run the files of domain N are in `output.dir/d0N`. Any other auxiliary stream with an interval and an
io_form is an error (WRF writes none by default).

### Restart Files & Resuming Simulations
`restart.interval` (seconds) writes restart files. With `output.format = wrfout`, CPPWRF writes WRF's
`wrfrst_d0N_<date>` files, including the restart stream, the alarm global attributes and every
nest domain. In CPU FP64 builds these files are identical to WRF's. CPPWRF also writes its own
`restart_<step>.nc` files, which hold the complete model state at bitwise precision: at every restart time and, with
`restart.interval > 0`, at the last step of the run.
`restart.end` (seconds, default 0 = none) stops writing restart files after that time.

`run.restart_file` resumes a run from either kind of file. A WRF `wrfrst_d01_<date>` file can come
from WRF or from CPPWRF. CPPWRF reads the restart stream (prognostic state, base state, physics
state); fields that WRF does not restart start from WRF's initial value. A nested run reads
`wrfrst_d0N_<date>` from the same directory for each nest. Resumed from WRF's restart files, the CPU
FP64 results are identical to WRF's resumed run (`tests/verify/run_wrf_files_test.sh`, references
from `tests/verify/make_resumed_refs.sh`). `run.run_time` counts from the simulation start, not from the
restart time; the files' dates count from the wrfrst file's `SIMULATION_START_DATE` (as wrf.exe, whose
namelist `start_*` of a resumed run is the restart time), whatever `run.start_date` says.

```ini
[restart]
interval = 3600   # restart files every 3600 seconds (1 hour)
```

To resume a simulation from a restart file:
```ini
[run]
case = real
run_time = 7200
restart_file = out/real/restart_000060.nc   # or .../wrfrst_d01_2026-10-12_01:00:00
```

CPPWRF's own `restart_<step>.nc` files record a format version (`CPPWRF_RESTART_VERSION`, now 9; files of 1.8.6 (version 8) are refused, resume from the wrfrst file: the scalars NSTEPS,
DECLIN and SOLCON as `SCALAR_<name>` attributes; WW, WW_M, PHP, ALT; the halo points of every field beyond the
domain's edges as `HALO_<name>`, the same in every decomposition and required when the file is read; the column physics' `VAR`; the step the run started at, convtrans_prep's averaging counter and the history, auxhist3,
auxinput4 and auxinput10 alarms with the configured history / auxhist3 / restart intervals, the restart alarm's
PrevRingTime and one-shot RingTime; REFL_10CM and Noah-MP's land-point flag, which WRF's restart stream leaves out; so
that a run resumed from the file continues the uninterrupted one bit for bit, also between two radiation, PBL or
cumulus calls, within a bucket, `prec_acc_dt`, `auxhist3` (output_diagnostics), FDDA or cumulus averaging period), the commit of the sources
(`CPPWRF_COMMIT`) and the run's options (`CPPWRF_OPTIONS`: every configuration key except `[run]`, `[restart]`,
`[output]`, `[real]`, `[dfi]`, `[cppwrf]`, `time.history_interval_s`, `phys.auxhist3_interval` and `phys.table_dir`). A resumed run
refuses a file of another format version, of another commit (unless `run.restart_any_commit = true`) or of a run with
other options, and names the differing options. The file is written as `restart_<step>.nc.partial` and renamed when it
is complete. WRF's `wrfrst` files are the restart across versions and changed
options.

A run resumed from a `wrfrst` file between two radiation calls equals WRF's resumed run, which is not always the
uninterrupted one: with `topo_shading = 1` WRF keeps SHADOWMASK in no restart stream and sets it only at the first
step and the radiation steps, so after the restart no shadow is cast until the next radiation call (the slope-dependent
shortwave of `slope_rad` changes); CPPWRF's own `restart_<step>.nc` keeps it and resumes exactly.

The restart alarm of a resumed run is WRF's: input_wrf sets its first ring to the restart time plus the file's
`WRF_ALARM_SECS_TIL_NEXT_RING_51`, it rings at the first step at or past that time and counts the interval from that
step (ESMF_ClockAdvance). With a `restart.interval` that is not a multiple of `time.dt` a resumed run therefore writes
its restart files at other times than the uninterrupted run (dt 50 s, interval 120 s, resumed at 150 s: 250, 400, 500,
650 s instead of 250, 400, 500, 600 s), and with `restart.interval = 0` it still writes one set at that first ring, as
WRF does. A run resumed from CPPWRF's own `restart_<step>.nc` continues the uninterrupted run instead: the same restart
times, and wrfrst files equal to its files (variables and attributes: START_DATE and the alarms count from the start of
the run that wrote the file). With another `output.out_interval` or `phys.auxhist3_interval` than that run, the history
or auxhist3 alarm rings at the new interval counted from that run's start; with `output_diagnostics = 1` another
`phys.auxhist3_interval` is refused (CLWRF's sums belong to the file's interval: resume from the wrfrst file). With
another `restart.interval` the restart alarm is that of a run resumed from WRF's file (first ring at the restart time
plus the file's `WRF_ALARM_SECS_TIL_NEXT_RING_51`).

A resumed run with `override_restart_timers = .true.` or `write_hist_at_0h_rst = .true.`, and a fixed-step run
resumed from a WRF-format wrfrst whose `Times` is not `ITIMESTEP` x dt after the start, stop as unverified unless
`cppwrf.allow_unverified = true`; with it they warn, run (the alarms reset from the namelist's
intervals, the history frame at the restart time written, as in WRF, or resuming at `ITIMESTEP` x dt) and mark the output files in `CPPWRF_UNVERIFIED_OPTIONS`.

When resuming, pre-restart rows in `diag.csv` are preserved automatically.

---

## 10. Verification & Validation

CPPWRF includes an independent, black-box verification suite located in `tests/verify/`.

### Independent Verification Harness (`verify.py`)
Run standard verification commands:
```bash
# Check idealized simulation physics & conservation laws
python3 tests/verify/verify.py check straka out/straka
python3 tests/verify/verify.py check warm_bubble out/warm_bubble
python3 tests/verify/verify.py check rest_state out/rest_state

# Field-by-field differential comparison against WRF reference run
python3 tests/verify/verify.py wrf /path/to/wrfout_d01 out/straka

# Compare two CPPWRF model runs (e.g. CPU vs GPU or FP32 vs FP64)
python3 tests/verify/verify.py compare out/cpu out/cuda --rtol 1e-4

# Grid convergence test (dx, dx/2, dx/4)
python3 tests/verify/verify.py convergence out/dx100 out/dx50 out/dx25
```

### Real-Data WRF Output Comparison (`compare_real.py`)
Compare CPPWRF real-data simulations directly against WRF reference runs:
```bash
python3 tests/verify/compare_real.py /path/to/wrfout_d01 out/real --interior 6
```

Reports maximum absolute differences and relative $L_2$ errors for `U`, `V`, `W`, total geopotential
(`PH + PHB`), dry column mass (`MU + MUB`) and pressure (`P + PB`). It also compares `QVAPOR` for moist
snapshots and, when available in both files, `QCLOUD`, `QRAIN`, `QICE`, `QSNOW`, `QGRAUP`, `QNICE`,
`QNRAIN`, `TKE`, `REFL_10CM`, `RAINNC` and `THM` (with 300 K added to WRF's value).

### Unit & Differential Physics Tests
Run the automated CTest unit and regression suites:
```bash
# Core C++ unit tests
ctest --test-dir build-cpu -L unit --output-on-failure

# Python translation tool tests
python3 -m unittest tests.tools.test_wrf2cppwrf
```

### The CPU Suite on GitHub or Colab

No workflow of this repository runs the unit checks on every pull request or push: they run, with the self-test, in
the CPU CI below, which is started for a commit. The comparison workflow uses WRF reference data.
The model runs against WRF need the WRF reference runs (WRF's inputs, its wrfout / wrfrst files and its builds). They
are public: the tars of `tests/verify/vm_data.txt` are release assets of
[cppwrf-data](https://github.com/Xassemblianist/cppwrf-data) (release `data-v1`: parts of 512 MiB, `SHA256SUMS`,
`TARS.txt`, `INDEX.tsv.gz`; `diff_data.tar` is replaced by `diff_runs.tar`, its WRF run files without the reference
machine's WRF build trees, whose files name that machine's paths; `v05_files_data.tar.links` and `v05_suite_refs.tar.links`
restore four links between ideal reference directories that pointed into that machine's home, unpacked after a job's
tars; a GitHub release holds at most 1000 assets, so tars added after `data-v1` filled up go to the next tar release,
`data-v3`, with the same metadata files, and the fetchers take each tar from the first of `data-v1`, `data-v3` that
lists it; `data-v2` is an earlier re-packing of `data-v1`'s tars into packs), and the full CPU FP64 suite (wrf_suite.py's CPU cases, the output files tests, the
ideal files test, the differential and ctest tests, the translator tests and the comparators' self-test) runs on free
GitHub-hosted runners with the workflow `suite.yml` of that repository. The references are Intel-made; on an AMD CPU
the model gives the same results (`CPPWRF_PORTABLE_LIBMVEC`, see below) and so does WRF's side of the differential
tests (`tests/phys/libmvec_intel.cpp`), so every runner (AMD EPYC or Intel Xeon) is used.

```bash
# the full suite of HEAD (or of any local commit: tools/ci/ci_submit.sh COMMIT)
tools/ci/ci_submit.sh
# some cases (exact names), with the translator tests and the self-test; --full adds the other jobs
tools/ci/ci_submit.sh HEAD --cases real_r1_fp64_cpu,real_n3_r8_fp64_cpu
```

- `tools/ci/ci_submit.sh [COMMIT]` (default HEAD) starts the workflow and waits for it. A commit that is not on
  origin/main travels as a git bundle (only the objects origin/main lacks) attached to the `jobs` release of
  cppwrf-data and deleted after the run; nothing is pushed to this repository. The result files (logs, no data) go to
  a run directory under the configured scratch path, or to the directory passed with `--out`. The script prints `tools/gcp/suite_status.sh`'s summary (`SUITE PASS n FAIL n
  SKIP n`, `files:`, `idealfiles:`, `diff:`, `ctest:`); exit 0 only for a run without FAIL or SKIP whose gate passed.
  Options: `--cases`, `--full`, `--data TAR,...` (instead of the cases' own tars), `--slow`, `--suite-jobs N` (default
  32), `--data-tag`, `--out`, `--hours`, `--no-wait`. It needs `gh` logged in with the right to start the workflow
  and upload release assets of cppwrf-data; no token is stored.
- The full comparison suite is dispatched manually through `.github/workflows/wrf_suite.yml` or `tools/ci/ci_submit.sh`.
- The workflow: `prep` takes the source and plans the jobs (`ci/plan.py`: the suite cases packed into jobs by their
  recorded times, `ci/times.txt`, and the download time of their tars; each job gets only the tars its cases read,
  `wrf_suite.py`'s `DATA`, or, for the files and translator tests, the tars holding the run directories they read),
  `build` compiles the CPU FP64 binary once as `tools/gcp/suite_body.sh` does (`-march=skylake`, Release, CUDA off),
  the `work` matrix runs the jobs in a Debian 13 container (gcc 14, gfortran 14, glibc 2.41, NetCDF 4.9.3, Python
  3.13: the packages of the machines that made the references) with OpenMP threads = the runner's vCPUs, and `gate`
  merges the logs and fails unless every job passed and the PASS lines are exactly the expected case list (a lost
  case is a FAIL, never a silent SKIP). At most 20 jobs run at once (the free plan's limit). The diff job takes
  WRF's build trees from the `wrf-build` release (built by `ci/wrf_build.sh` as below) instead of the reference
  machine's. An earlier full run with 13 suite jobs, 2 files jobs, idealfiles, diff and checks took about 45 min from start
  to gate. The longest job took about 40 min, including up to 20 min for downloads.
- WRF references: the workflow `wrfref.yml` of cppwrf-data builds WRF v4.8.0 from the release source as the
  references were built (`configure` option 32, serial gfortran / gcc, basic nesting, `-r8`; and with
  `-fdefault-double-8`), keeps each build as an asset of its `wrf-build` release, runs `tools/gcp/wrf_ref_run.py`
  lines (`NAME BASE_RUN r8|r8d8 section.key=value ...`) on given data tars and returns the run directories as assets of
  its `wrfref` release; `rerun` runs WRF again in copies of existing reference directories and compares every output
  file's MD5 with the reference's (a different file is compared variable by variable, `ci/nc_same.py`). wrf.exe runs
  with CPPWRF's `tests/phys/libmvec_intel.cpp` preloaded (glibc's vector log / log10 with Intel's bits: on an AMD
  runner WRF's own libmvec calls change the results). The whole references are in `v05_suite_refs.tar`
  (`suite_data.tar` keeps only the compared variables). R1 1 h came back with the reference's MD5 on an AMD EPYC
  runner; P1 1 h equal in every variable but RQCBLTEN and RQIBLTEN (which the suite does not compare):
  `gh workflow run wrfref.yml -R Xassemblianist/cppwrf-data -f tag=NAME -f data=suite_data.tar,v05_suite_refs.tar -f rerun="wrf_runs/run_R1_r8:r8"`.
  A new reference is then staged into a new data tar (a later port task) and added to `vm_data.txt` and the release.
- Not on GitHub: the slow cases' data (`long_data.tar`, `long72_data.tar`, `long72n3_data.tar`) are not in the
  data release yet, and GPU runs need a GPU machine.

The CUDA release checks use an NVIDIA GPU host. See [RELEASE_NOTES.md](RELEASE_NOTES.md) for the tested
toolkits, architectures and runs.

The suite's cases are defined in `tests/verify/cases/` (one file per group, `NN_<group>.py`, loaded in the order of
their names; `wrf_suite.py --list` prints them all). A group file defines `CASES`, `DATA` (the data tars each case
reads, in `vm_data.txt`'s order) and `STATUS` (its rows of the case table in [STATUS.md](STATUS.md), which
`wrf_suite.py --status-table docs/STATUS.md` writes). `tests/verify/case_data.py LISTDIR [--write]` derives `DATA`
from the tars' file lists and checks or writes it. Read the lists locally or on GitHub CI. The Colab guard
refuses the CPU runtime requested by `tools/colab/colab_tarlist.sh`.

---

## 11. Performance

The headline benchmark is the full-node benchmark of 2026-12-07 (CPPWRF 1.8.1): one NVIDIA RTX PRO 6000 Blackwell
against GNU WRF v4.8.0 (gfortran 14.2, MPICH 4.2.1) on a whole Google Cloud `c3-highcpu-176` (2 x Intel Xeon
Platinum 8481C, 88 cores / 176 vCPUs), WRF at its fastest of eight screened layouts and the faster of its stock and
`-O3 -march=native -funroll-loops` builds, on C1-C4, M15 and L15. Steady stepping (history off): CUDA FP32 identity
4.4x to 8.1x faster than WRF real\*4, CUDA FP64 1.8x to 3.1x faster than WRF real\*8; whole runs with hourly
NetCDF-4 history 4.1x to 7.8x and 2.2x to 4.6x. Intel, AMD and NVIDIA Fortran compilers, WRF's I/O quilting,
parallel NetCDF and runs over several nodes were not measured. Conditions, cases and the ms-per-step table:
[README.md](../README.md#performance).

See [PERF.md](PERF.md) for the v1.3.0 paper benchmark (`9f9bb77`) and earlier measurements, which compared one GPU
with a 24-core / 48-vCPU slice of an AMD EPYC 9B45 (one Colab G4), not a full node. The paper run used
an RTX PRO 6000 Blackwell and an EPYC 9B45 with 48 hardware threads, stock GNU WRF v4.8.0 real\*4 and real\*8,
and history off. On C1 (P4, 15-minute radiation), WRF real\*4 and real\*8 took 2.90 and 4.36 seconds per
simulated hour in steady stepping. Fast CUDA FP32 and CUDA FP64 took 0.46 and 1.54 seconds per simulated hour.

CPPWRF compresses NetCDF-4 output on host threads before HDF5 writes it. `CPPWRF_NC_THREADS=N` sets the pool
size (up to 64, 1 for serial compression, 0 for HDF5's filter). `CPPWRF_IO_TIMING=1` logs record timing.

### GPU memory

GPU memory holds the fields, physics tables, work buffers and the local memory CUDA reserves for active threads.
The column physics and RRTMG work buffers can use up to one quarter of device memory together.
`CPPWRF_DEVICE_MEMORY_MIB=N` sizes those buffers for a device of N MiB. Use `CPPWRF_MEMINFO=1` to print the
footprint and `cppwrf-fit namelist.input` for an estimate before running. [PERF.md](PERF.md) has the measured peaks.
