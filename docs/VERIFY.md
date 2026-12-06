# Verify CPPWRF on your own machine

CPPWRF's central claim is that, in its verified configurations, its output is bit-identical to WRF v4.8.0's. You do
not have to take that from us. One command builds CPPWRF from the source on your Linux machine, downloads WRF's own
output files for a small set of cases from the public data release, runs the cases and compares every value at
tolerance 0. It needs no WRF build, no Fortran compiler, no MPI and nothing from our infrastructure beyond the public
release assets on GitHub. The Turkish summary is [tr/DOGRULA.md](tr/DOGRULA.md).

```bash
git clone https://github.com/Xassemblianist/CPPWRF.git && cd CPPWRF
bash tools/verify/verify_my_machine.sh            # all curated cases
bash tools/verify/verify_my_machine.sh --quick    # the three quick cases only
```

The last lines say `RESULT: VERIFIED`, `RESULT: MISMATCH` or `RESULT: NOT VERIFIED`, and the report is written to
`build-verify/cppwrf_verify_report.txt`.

## What it proves, and what it does not

For each case the tool runs CPPWRF on the inputs WRF ran on (the `wrfinput` / `wrfbdy` files of WRF's `real.exe`, or
the `ideal.exe` sounding) and compares CPPWRF's `wrfout` files with WRF's:

- every variable of WRF's file, every WRF output time up to the end of the case, the types and the attributes;
- at tolerance 0: a value passes only if it is the same bits; NaN equals only NaN, and -0 differs from +0;
- with the comparison code of the project's own continuous integration (`tests/verify/wrf_suite.py`,
  `tests/verify/exact.py`), on exactly the named cases.

A `VERIFIED` result is a statement about these cases, built and run on your machine. It is not a statement about
every namelist: the verified configurations are listed in [STATUS.md](STATUS.md) and
[FP32_IDENTITY.md](FP32_IDENTITY.md), and the full suite behind them (several hundred cases) runs in the project's
CI. The WRF side is not rebuilt here: the references are WRF's output files as published. Building WRF v4.8.0
yourself and comparing its output with CPPWRF's is done with `cppwrf-compare` ([TOOLS.md](TOOLS.md)).

## The cases

| Case | Build | What it covers |
|---|---|---|
| `ideal_grav2d_x_fp64_cpu` (quick) | CPU FP64 | 2-D density current (`em_grav2d_x`): the `ideal.exe` initial state and the dynamical core, 15 min |
| `ideal_quarter_ss_k2_fp64_cpu` (quick) | CPU FP64 | 3-D supercell (`em_quarter_ss`) with Kessler microphysics and the TKE closure, 10 min |
| `real_p1_fp32_cpu_1h` (quick) | CPU FP32 | FP32 against WRF real\*4: a real-data forecast with the revised MM5 surface layer, Noah and YSU; the 13 variables of WRF's final frame after 1 h |
| `real_p4_r8_fp64_cpu_1h` | CPU FP64 | a real-data forecast with a full physics suite (WSM6, Kain-Fritsch, RRTMG, YSU, Noah), 219 variables every 10 min for 1 h |
| `real_n3_r8_fp64_cpu` | CPU FP64 | a two-way nest with physics on both domains, both domains' history every parent step (every minute) for 3 parent steps |
| `dropin_rsm_p1_r8_fp64_cpu` | CPU FP64 | restart: `cppwrf-wrf` in a WRF run directory resumes from WRF's own `wrfrst` file and is compared with WRF's resumed run |
| `real_p4_fp32_cpu_1h` | CPU FP32 | FP32 against WRF real\*4: the full physics suite, 219 variables every 10 min for 1 h |

The real-data cases start from a NOAA GFS 0.25 degree analysis (12 October 2026, 00 UTC) through WPS and WRF's
`real.exe`. `bash tools/verify/verify_my_machine.sh --list` prints the cases with the size of
their data. `--cases NAME,NAME` runs a selection.

In `dropin_rsm_p1_r8_fp64_cpu`, two of WRF's 175 variables (`RQCBLTEN`, `RQIBLTEN`) are not counted: WRF leaves them
uninitialised in this configuration. The report line names them.

## Conditions

Bit identity is stated under these conditions; the report prints them and says whether your machine is inside them.

- **The WRF references** are WRF v4.8.0 built with gfortran 14.2 on Debian 13 (glibc 2.41), run as one process on
  Intel CPUs: real\*8 (`-r8`) for the FP64 cases and the default real\*4 for the FP32 cases. WRF's own last bits
  change with the compiler, its flags and the MPI layout.
- **Your build** is x86-64 Linux with GNU compilers. The verified builds use g++ 14.2; g++ 11 to 14 are known to work.
  aarch64 compiles but is not verified.
- **CPU FP64 calls your machine's glibc math library.** The stated system is glibc 2.41 (Debian 13). On another glibc
  version an FP64 difference can come from that library; the report then marks the FP64 cases as outside the stated
  conditions. A match there still counts, and a mismatch is no contradiction of the claim. To check under the stated
  conditions on any distribution, use the Debian 13 container below.
- **CPU FP32 does not depend on your glibc version** on x86-64: the FP32 build carries glibc 2.41's float functions
  in the executable.
- **Intel and AMD CPUs give the same result.** CPPWRF computes glibc's vector `log` / `log10` as they come out on
  Intel on every x86-64 CPU (`CPPWRF_PORTABLE_LIBMVEC`, [INSTALL.md](INSTALL.md)). Tested generations: Intel Comet
  Lake, Emerald Rapids and Granite Rapids; AMD Zen 3, Zen 4 and Zen 5. Older CPUs were not tested.

## Requirements

- Linux on x86-64, about 8 GB of free disk (the tool checks before it starts: about 7 GB for the default cases, 4 GB
  with `--quick`, 10 GB with `--gpu`), network access to github.com. The tool starts one compile job per 2 GB
  of memory (`--jobs N` sets it); the measured runs below had 16 GB.
- A C and a C++20 compiler (GNU, g++ 11 or later), CMake 3.24 or later, make or ninja.
- The NetCDF-C, HDF5 and zlib development files.
- Python 3.8 or later with `numpy` and `netCDF4`.

On Debian 13 or Ubuntu 24.04:

```bash
sudo apt-get install -y build-essential cmake libnetcdf-dev libhdf5-dev zlib1g-dev python3 python3-numpy python3-netcdf4 git ca-certificates
```

The tool checks these first and stops with the list of what is missing. It installs nothing and writes only into its
work directory (`build-verify` in the source tree, or `--work DIR`).

### In a clean container

With Docker, the same check in a pristine Debian 13 image, the system of the WRF references:

```bash
git clone https://github.com/Xassemblianist/CPPWRF.git && cd CPPWRF
docker run --rm -v "$PWD:/src" -w /src debian:13 bash -c '
  apt-get update && apt-get install -y build-essential cmake libnetcdf-dev libhdf5-dev zlib1g-dev \
    python3 python3-numpy python3-netcdf4 git ca-certificates &&
  bash tools/verify/verify_my_machine.sh'
```

The project's CI runs exactly this in `debian:13` and `ubuntu:24.04` images on GitHub-hosted runners
(`.github/workflows/verify_clean.yml`).

## Download, time and disk

| | Cases | Download | Data on disk |
|---|---|---|---|
| `--quick` | 3 | 64 MB | 64 MB |
| default | 7 | 1.35 GB | 1.42 GB |

The two builds and the run directories take about 3 GB more. Measured in the project's CI on GitHub-hosted runners
with 4 CPUs and 16 GB of memory, from a pristine container to the result:

| Step | Debian 13 (AMD EPYC 9V74) | Ubuntu 24.04 (Intel Xeon 8573C) |
|---|---|---|
| data (1.35 GB) | 16 s | 26 s |
| build CPU FP64, `-j4` | 11 min | 10 min |
| build CPU FP32, `-j4` | 11 min | 10 min |
| the 7 cases, 4 threads | 5 min | 6 min |
| total | 28 min | 26 min |

Both runs ended with `VERIFIED: 7/7` (commit `04aa76e1`, 5 December 2026). The Ubuntu 24.04 image has glibc 2.39 and
g++ 13.3, so its FP64 cases ran outside the stated conditions; they matched there too. That is one observation, not
a wider claim.

## What the tool does

1. **Prerequisites.** It checks the list above and prints the machine and the tool chain (operating system, glibc,
   CPU model, compilers, CMake, NetCDF, Python). The report holds no host name, user name or path.
2. **Data.** For the selected cases it reads the needed files from their places inside the tars of the public release
   [`data-v1`](https://github.com/Xassemblianist/cppwrf-data/releases/tag/data-v1) (a tar that the manifest records
   in a later release, from that release) with HTTP range requests, so no tar is downloaded whole. Every file is checked against the sha256 recorded in `tools/verify/verify_data.tsv`.
   A second run downloads nothing and checks the files again.
3. **Build.** `cmake --fresh -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON` (CPU FP64) and
   `-DCPPWRF_DOUBLE=OFF` (CPU FP32) with the source tree's default options, in the work directory. Each
   configuration starts from a fresh CMake cache, so an option of an earlier run does not stay. `--cmake-arg` adds
   options (for example `--cmake-arg -DCMAKE_CXX_COMPILER=g++-14`); it cannot set the options that make a build what
   it is (`CPPWRF_DOUBLE`, `CPPWRF_ENABLE_CUDA`, `CPPWRF_ENABLE_HIP`, `CPPWRF_CUDA_FP32_IDENTITY`,
   `CPPWRF_CUDA_GLIBC_MATH`) or load an initial cache (`-C`), and the build's `CMakeCache.txt` must hold the build's
   values. `--jobs N` sets the compile jobs.
4. **Binaries.** Every binary, built by the tool or given with `--cpu-dp`, `--cpu-sp`, `--cuda-dp` or `--cuda-sp-id`,
   is asked what it is (`cppwrf --version`: backend, precision, build and commit). A binary that is another build than
   the one it is given as (a CPU binary as `--cuda-dp`, the fast CUDA FP32 build as `--cuda-sp-id`, FP64 as FP32) or
   that was built from another commit than the source tree's is refused: the cases, references and comparison come
   from the source tree. In a source archive (no git checkout) there is no commit to compare; the report says so. Given binaries are checked before the data is downloaded.
5. **Cases.** `tests/verify/wrf_suite.py --only <the cases> --exact` runs them one after another and compares.
   `CPPWRF_*` environment variables (for example `CPPWRF_TILES`, `CPPWRF_LW_BANDSWEEP`) select other code paths of
   the model: the tool clears them for the builds and the cases and names them in the report.
6. **Verdict.** A case counts only if its result line is a comparison with WRF at tolerance 0 that covered at least
   the frames, variables and files recorded for it in `tools/verify/verify_cases.json` (a GPU twin: those of its CPU
   case, as it compares the same WRF files), that left out no variable other than those listed for the case
   (`uncounted`) and that says nothing was "not compared" (for example the global attributes).

The tool refuses instead of passing. `NOT VERIFIED` (exit status 2) means that it could not give a verdict: a
missing prerequisite, a failed build, a binary that is not the build it runs as or not the source tree's commit, data
that is missing or differs from its sha256, a case that was skipped or gave no result, or a comparison that covered
or counted less than expected. `MISMATCH` (exit status 1) means that a case ran and differs from WRF. Only exit status
0 is `VERIFIED`.

## Reading the report

```text
Cases:
  PASS     real_p4_r8_fp64_cpu_1h  [CPU FP64]
           real-data forecast with a full physics suite (...), 1 h
           PASS  real_p4_r8_fp64_cpu_1h t=3600s exact: 7/7 WRF frames, 219/219 WRF variables (0 without Time) in 1 file pairs  [vs WRF tol 0]  (115 s)
...
RESULT: VERIFIED: 7/7 cases bit-identical to WRF v4.8.0's output at tolerance 0
```

The third line of each case is the comparison's own line: the WRF output times and variables that were compared
(compared / present in WRF's file), the number of file pairs, what it was compared with (`[vs WRF tol 0]`) and the
time of the run and the comparison. Above the cases the report gives the source commit (with the number of modified
and untracked files), the data release, the `CPPWRF_*` variables it cleared, the stated conditions and your machine;
then each build: the binary's own `cppwrf --version` line, the compilers and `CPPWRF_*` options read from the build's
`CMakeCache.txt`, the model's C++ flags read from the build files (`flags.make` or `build.ninja`), and whether the builds are inside the conditions (judged on the build's compiler, not on
the one first on the `PATH`). A given binary without a `CMakeCache.txt` beside it is marked outside the conditions:
its compiler and options are not established. Below the cases come the time of each step and, with given binaries,
a result line that says they were checked but not built by this run.

## GPU

`--gpu` also builds the CUDA FP64 and the CUDA FP32 identity builds and runs the GPU twins of the cases that have
one (`--gpu-only`: only those). It needs the CUDA Toolkit 12.1 or later and an NVIDIA GPU ([INSTALL.md](INSTALL.md));
the CUDA builds take much longer to compile. GPU results are verified on NVIDIA sm_75, sm_80, sm_89 and sm_120
([STATUS.md](STATUS.md)); AMD GPUs are not verified. The clean-machine CI does not run the GPU path (its runners
have no GPU).

## Sending us your result

We would like to hear the result, whichever it is. Send `build-verify/cppwrf_verify_report.txt` to
<omer@cppwrf.org>, or open an issue at <https://github.com/Xassemblianist/CPPWRF/issues>. For a `MISMATCH` or a
refusal you did not expect, please add the directory `build-verify/logs`. The report holds the machine's operating
system, CPU model and tool chain versions, and no host name, user name or path: the tool writes the work directory
as `<work>`, the source tree as `<source>`, the home directory as `~` and any other path as its file name. The
logs keep the full paths; read them before you post them in a public issue, or send them by mail instead.

## For maintainers

`tools/verify/verify_cases.json` is the curated list with the counts each case must reach. `tools/verify/verify_data.tsv`
is made by `tools/verify/verify_manifest.py` from the live release (it reads the tar headers with range requests and
each needed file once for its sha256); run it again when a curated case's references or inputs change in the data
release, and `--check` to see whether the file is current. `tests/verify/verify_tool_test.py` (ctest `verify_tool`)
checks the refusal paths.
