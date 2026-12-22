# CPPWRF

[![Latest release](https://img.shields.io/github/v/release/Xassemblianist/CPPWRF)](https://github.com/Xassemblianist/CPPWRF/releases/latest)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/license-GPL--3.0--or--later-blue)](LICENSE)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24442751.svg)](https://doi.org/10.5281/zenodo.24442751)
[![Site](https://img.shields.io/badge/site-cppwrf.org-006477)](https://cppwrf.org)
[![Sponsor](https://img.shields.io/badge/sponsor-GitHub%20Sponsors-ea4aaa)](https://github.com/sponsors/Xassemblianist)

CPPWRF is a C++20 / CUDA port of the WRF-ARW v4.8.0 weather model: the dynamical core, the physics, static and moving
nests, `real.exe` and `ideal.exe`. One source tree builds for CPUs (OpenMP, MPI) and NVIDIA GPUs (CUDA), in FP64 or
FP32. It runs in an existing WRF run directory: it reads `namelist.input` and WRF's `wrfinput` / `wrfbdy` (or WPS's
`met_em`) files and writes WRF's `wrfout` and `wrfrst` files. An option that is not ported stops the run with a
message; it is never ignored silently.

On one NVIDIA RTX PRO 6000 Blackwell, CPPWRF's CUDA FP32 identity build ran 4.4x to 8.1x faster per time step than
GNU WRF v4.8.0 real\*4 on a full two-socket node of 88 Intel Sapphire Rapids cores (176 vCPUs), and its CUDA FP64
build 1.8x to 3.1x faster than WRF real\*8, on six real-data cases (benchmark of 2026-12-07 with CPPWRF 1.8.1;
steady stepping, history off, WRF at its fastest MPI / OpenMP layout and the faster of its stock and
`-O3 -march=native` builds; gfortran 14.2 only). Conditions and the whole-run times with hourly output:
[Performance](#performance).

## Verification at a glance

CPPWRF is checked against WRF itself: the same inputs go through WRF v4.8.0 and CPPWRF, and every compared value of
every variable and output time must match. "Bit-identical" below means tolerance 0 (signed zeros distinguished, NaN
matched with NaN) in the verified configurations of [docs/STATUS.md](docs/STATUS.md), against WRF v4.8.0 built with
gfortran 14.2 and glibc 2.41 and run as one process: real\*8 (`-r8`, or `-r8 -fdefault-double-8` where noted) for FP64,
the default real\*4 for FP32. Two configurations have a patched WRF as the reference, because stock 4.8.0 reads
uninitialised memory or aborts there: the Shin-Hong PBL (the one patch of WRF PR #2376) and Noah-MP on nests in FP64 (a Registry
fix of its integer fields). WRF's own last bits change with the compiler, its flags and the
MPI layout.

| Build | Compared with | v<!-- fact:version -->1.8.6<!-- /fact --> results |
|---|---|---|
| CPU and CUDA FP64 | WRF real\*8 (`-r8`, or `-r8 -fdefault-double-8` where noted) | CPU FP64 bit-identical: the full CPU CI at <!-- fact:candidate -->8f84774d<!-- /fact --> (GitLab pipeline <!-- fact:cpu_ci_pipeline -->3231443557<!-- /fact -->): <!-- fact:suite_checks -->1,175<!-- /fact --> suite checks, <!-- fact:suite_wrf_checks -->1,173<!-- /fact --> of them against WRF at tolerance 0 and <!-- fact:suite_self_checks -->2<!-- /fact --> CPPWRF self-consistency checks, <!-- fact:diff_tests -->58<!-- /fact --> differential tests, <!-- fact:ctest -->119 / 122<!-- /fact --> ctest tests of the CPU FP64 / FP32 builds. CUDA FP64: <!-- fact:gpu_dp_checks -->217/217<!-- /fact --> `cuda_dp` legs on <!-- fact:gpu_dp_host -->an NVIDIA GeForce RTX 5070 Ti (sm_120, nvcc 13.1.115)<!-- /fact --> (<!-- fact:gpu_dp_wrf_checks -->217<!-- /fact --> against WRF at tolerance 0); 42 legs that reach device code changed since 1.8.5 were not run; the other legs not run rest on earlier GPU proofs, by a comparison of sm_120 machine instructions (not of constant tables or host code) ([verification](docs/RELEASE_NOTES.md#186-verification)) |
| CPU and CUDA FP32 identity (default FP32) | WRF real\*4 (default build) | bit-identical in the cases of [docs/FP32_IDENTITY.md](docs/FP32_IDENTITY.md): CPU FP32 (<!-- fact:fp32_cpu_cases -->384<!-- /fact --> cases) in the CPU CI above; CUDA FP32 identity: <!-- fact:gpu_id_checks -->50/50<!-- /fact --> checks at tolerance 0 on <!-- fact:gpu_id_host -->an NVIDIA GeForce RTX 5070 Ti (sm_120, nvcc 13.1.115)<!-- /fact -->, every case with Noah-MP among them; the other 369 passed for 1.8.5 on a Colab L4 (sm_89) and were not run for 1.8.6: their kernels have the same sm_120 machine instructions (constant tables and host code were not compared) |
| CUDA FP32 fast (opt-in, `-DCPPWRF_CUDA_FP32_IDENTITY=OFF`; deprecated in 1.8.0, scheduled for removal in 1.9.0) | WRF, by relative L2 error | excluded from release GPU proofs since 1.8.0 ([status](docs/STATUS.md)); 1.7.4: 47/47 checks on a Colab G4 (sm_120) |

Details of the release candidate <!-- fact:candidate -->8f84774d<!-- /fact -->:
[docs/RELEASE_NOTES.md](docs/RELEASE_NOTES.md#186-verification); the 1.8.5 results: [1.8.5 verification](docs/RELEASE_NOTES.md#185-verification).

Most schemes are also tested alone: the C++ port and WRF's own compiled Fortran object run on the same column inputs
and must give the same bits (`ctest -L diff`, <!-- fact:diff_tests -->58<!-- /fact --> tests; schemes without such a test, as RRTMG, are checked by the model
runs). FP32 identity covers fewer configurations than FP64: only the cases listed
in [docs/FP32_IDENTITY.md](docs/FP32_IDENTITY.md) are checked against WRF real\*4. The FP32 builds refuse a few
options (among them Goddard microphysics, DFI, `nwp_diagnostics` with Thompson, `tslist` and some nest combinations), and every build checks a run's combination of schemes and features against the suite's cases
(`data/verified_combos.txt`), the FP32 builds also its other option values (`data/verified_options.txt`): what they
accept, what stops a run and what `&cppwrf allow_unverified = .true.` overrides is stated once, in the User Guide's
[Verified combinations](docs/USER_GUIDE.md#verified-combinations) and
[Option values of the FP32 builds](docs/USER_GUIDE.md#option-values-of-the-fp32-builds). Terms are explained in the [glossary](docs/GLOSSARY.md).

## Quick start

With Docker on x86-64 (add `--gpus all` and use the `latest-cuda` image on an NVIDIA GPU):

```bash
# 1. A three-hour demo forecast with a map, from GFS data (writes to ./out)
docker run --rm -v "$PWD/out:/out" ghcr.io/xassemblianist/cppwrf:latest-cpu quickstart

# 2. In your own WRF run directory: which namelist options are ported?
docker run --rm -u "$(id -u):$(id -g)" -v "$PWD:/work" ghcr.io/xassemblianist/cppwrf:latest-cpu cppwrf-check namelist.input

# 3. Run the case there (wrfinput / wrfbdy, or met_em files) and write wrfout and rsl logs
docker run --rm -u "$(id -u):$(id -g)" -v "$PWD:/work" ghcr.io/xassemblianist/cppwrf:latest-cpu
```

The images bundle WPS 4.6.0 and the WRF 4.8.0 physics tables. Copy linked inputs whose targets are outside the mounted
directory (`cp -L`), or mount a parent directory. The CUDA image is Ubuntu 24.04 (glibc 2.39): its FP32 builds do not
depend on that libm, but compare its FP64 results with a reference before relying on bit identity
([details](docs/QUICKSTART.md#docker-one-command)). Without Docker, `cppwrf-check namelist.input` and `cppwrf run` do
the same in an installed CPPWRF.

- **Install:** [docs/INSTALL.md](docs/INSTALL.md) (builds, `cmake --install`, tarballs made from a build (releases attach none), containers, the
  self-test). Turkish: [docs/tr/KURULUM.md](docs/tr/KURULUM.md).
- **Quick start:** [docs/QUICKSTART.md](docs/QUICKSTART.md) goes from GFS through WPS, `cppwrf-realexe` and
  `cppwrf-wrf` to a map. Turkish: [docs/tr/HIZLI_BASLANGIC.md](docs/tr/HIZLI_BASLANGIC.md).
- **Migrating from WRF:** [docs/MIGRATING_FROM_WRF.md](docs/MIGRATING_FROM_WRF.md). `cppwrf-wrf` replaces `wrf.exe`
  and `cppwrf-realexe` replaces `real.exe` in a WRF run directory: the same file names, `rsl` logs and
  `SUCCESS COMPLETE WRF`. `cppwrf run` runs both and picks the GPU or the CPU build; `--dry-run` shows the plan.
- **Questions:** [docs/FAQ.md](docs/FAQ.md) and the [glossary](docs/GLOSSARY.md).
- **Python:** [docs/PYTHON.md](docs/PYTHON.md) (`pip install ./python`: namelists, runs, wrfout files with diagnostics).
- **Tools:** [docs/TOOLS.md](docs/TOOLS.md): `cppwrf-compare` compares two runs' output, `cppwrf-bench` measures
  this machine, `cppwrf-fit namelist.input` estimates a run's memory and time.
- **Post-processing:** [docs/POST.md](docs/POST.md): `cppwrf-post` writes forecaster fields (wrf-python's methods)
  as CF NetCDF and GRIB2. Turkish: [docs/tr/SON_ISLEM.md](docs/tr/SON_ISLEM.md).
- **Scoring against observations:** [docs/VERIFY_OBS.md](docs/VERIFY_OBS.md): `cppwrf-verify-obs` scores a run
  against METAR, ISD or your own station observations. Turkish: [docs/tr/GOZLEM_DOGRULAMA.md](docs/tr/GOZLEM_DOGRULAMA.md).
- **Verify it yourself:** [docs/VERIFY.md](docs/VERIFY.md): `bash tools/verify/verify_my_machine.sh` builds CPPWRF
  on your machine, downloads WRF's own output for a small set of cases from the public data release and compares
  at tolerance 0. Turkish: [docs/tr/DOGRULA.md](docs/tr/DOGRULA.md).

Version <!-- fact:version -->1.8.6<!-- /fact --> ([release notes](docs/RELEASE_NOTES.md), [changelog](CHANGELOG.md#186-2026-12-22)). Concept DOI for
all versions: [10.5281/zenodo.24442751](https://doi.org/10.5281/zenodo.24442751). Version 1.8.5:
[10.5281/zenodo.25417131](https://doi.org/10.5281/zenodo.25417131). Version 1.8.4:
[10.5281/zenodo.25226350](https://doi.org/10.5281/zenodo.25226350); version 1.8.3:
[10.5281/zenodo.25130207](https://doi.org/10.5281/zenodo.25130207).

## What is ported

| Area | WRF options |
|---|---|
| Dynamics | RK3 split-explicit, adaptive time step (one domain or one two-way nest), implicit-explicit vertical advection (one domain), digital filter initialisation (DDFI, TDFI; FP64, one domain), hybrid coordinate, map projections (Lambert, Mercator, polar), terrain; specified, open, periodic and symmetric boundaries; damping, 5th/6th-order, monotonic and WENO advection, positive-definite moisture |
| Diffusion | diff_opt 1 and 2; km_opt 1-4 (constant K, Smagorinsky, 1.5-order TKE); km_opt 5 (SMS-3DTKE; one real-data domain, one patch); 6th-order diffusion |
| Microphysics | Kessler, Purdue Lin, WSM3, WSM5, WSM6, WDM5, WDM6, Thompson, aerosol-aware Thompson (`mp_physics = 28`), Morrison two-moment, P3 (one ice category), NSSL 2-moment with hail (18 / 17); Ferrier-Aligo (5; one domain or one two-way nest); Goddard 4-ice (7) in FP64 on one domain; radar reflectivity |
| Cumulus | Kain-Fritsch, multi-scale Kain-Fritsch, Betts-Miller-Janjic, Grell-Freitas-Li, Grell-3D ensemble, Tiedtke, New Tiedtke |
| PBL and surface layer | YSU, MYJ, ACM2, MYNN-EDMF with most of its options, BouLac, QNSE with the EDKF mass flux, Shin-Hong (one domain); LES nests without a PBL scheme under a PBL parent; revised MM5, Eta, Pleim-Xiu, MYNN and QNSE surface layers; gravity wave drag (gwd_opt 1) and the NOAA/GSL orographic drag (gwd_opt 3; one domain, YSU) |
| Land surface | 5-layer slab, Noah, Noah-MP (its options without extra input fields), RUC; Pleim-Xiu LSM (one domain); single-layer urban canopy model; BEP multi-layer urban canopy model (Noah with YSU, one domain, restarts; with BouLac in FP64, one domain, no restarts) and BEP+BEM (Noah and YSU, one domain, restarts); 1-D ocean mixed layer (revised MM5 surface layer, Noah or Noah-MP); 3-D PWP ocean (one domain, one patch); CLM lake model with Noah or Noah-MP (one domain or two-way nests in FP64; in FP32 verified with Noah only, and refused with other LSMs on nests); the lake model and the UCM not on moving nests; fractional sea ice, SST update |
| Radiation | RRTMG LW and SW, RRTM LW, Dudhia SW, cumulus clouds in radiation, McICA; with RRTMG on one domain: cloud fractions icloud 2 / 3, the surface shortwave interpolated between radiation steps (swint_opt 1), the Tegen aerosol climatology (aer_opt 1), aer_opt 2 and, with `mp_physics = 28` in FP64, aer_opt 3 (fixed time step) |
| Stochastic physics | SKEBS, SPPT, random perturbations and SPP (`&stoch`) on one real-data domain, FP32 builds only (WRF's `-r8` build has no valid patterns) |
| Nesting and nudging | one-way and two-way nests with feedback and smoothing (the schemes verified on nests, in FP64 and FP32, are listed in [docs/STATUS.md](docs/STATUS.md)); prescribed moves (also with WRF's CONUS and tropical physics suites, FP64) and vortex following of a nest of domain 1; nests initialised through input stream 2 (`fine_input_stream = 2`); grid (analysis) nudging; surface analysis nudging (`grid_sfdda = 1`, one patch); spectral nudging in FP32; observation nudging (Lambert conformal grids) |
| Pre-processing | `cppwrf_real` (real.exe from WPS met_em files, for no LSM, slab, Noah and Noah-MP; RUC, Pleim-Xiu, lake and urban inputs come from WRF's `real.exe`), `cppwrf_ndown` (ndown.exe, offline one-way nesting, in the configuration of its references) and WRF's ideal.exe cases |
| Diagnostics and I/O | buckets, precipitation windows, output_diagnostics (auxhist3), nwp_diagnostics, lightning diagnostics (`lightning_option` 1, 2, 3, 11; one domain, one patch), pressure and height diagnostics (auxhist23 and auxhist22), tslist time series and profiles, WRF NetCDF wrfout / wrfrst, iofields |

WRF's `namelist.input` works as is: `tools/wrf2cppwrf.py` translates it, including `physics_suite`. An option
without a port is reported as an error and never silently ignored. MPI runs give WRF's bits in every tested layout
on one machine: up to 48 CPU ranks, and CUDA FP64 and FP32 identity on two GPUs (Kaggle, 2 x Tesla T4: 1.87 - 2.00x
one T4's steady-stepping speed on 1.9 M and 4.3 M cell domains, history off, [docs/MPI.md](docs/MPI.md#62-speed-one-t4-against-two)).
Runs across several nodes, more than two GPUs and GPU-aware MPI use the same code but have not been tested yet.

Not ported, among others: WRF-Chem, WRF-Hydro, WRF-Fire, WRFDA, stochastic physics in FP64 or on nests, the
multilayer urban models (BEP, BEP+BEM) and the 3-D PWP ocean on nests, vertical nest refinement and I/O forms other than NetCDF. Several
ported options are limited to certain combinations (for example moving nests, the adaptive time step and spectral or
observation nudging). `cppwrf-check namelist.input` checks a given case; the full lists are in
[docs/STATUS.md](docs/STATUS.md#not-yet-implemented) and [docs/USER_GUIDE.md](docs/USER_GUIDE.md#rejected-options-and-why).

**Release history.** Version 1.8.2 made the acoustic small steps and the Kain-Fritsch scheme faster: in the timed runs the old and new
forms wrote byte-identical outputs, and separately the suite's comparisons with WRF pass at tolerance 0 with the new
forms in CPU FP64, CPU FP32, CUDA FP64 and CUDA FP32 identity (the CPU CI's 2 CPPWRF self-consistency checks are no
WRF comparison; the fast CUDA FP32 build, compared by relative L2 error, is not part of the 1.8.2 GPU runs). On an RTX PRO 6000 Blackwell, the acoustic step
change (the last-substep skip in every build, the other three forms in the CPU, CUDA FP64, CUDA FP32 identity and
HIP builds; the HIP builds have not run on an AMD GPU) cut the time per step by up to 5.5 % in CUDA FP32 identity and up to 3.5 % in CUDA FP64 in the timed cases,
and the Kain-Fritsch change (CPU, CUDA FP64 and CUDA FP32 identity builds) cut the KF kernel's time by 13-27 % (the
steady time per step by 0 to 1.7 % with its side-stream overlap on; no measurable change on M15 and L15). 86 new CPU FP32 cases with CUDA FP32 identity twins
include the first idealized cases compared with WRF real\*4 at tolerance 0 (initialised as its `ideal.exe` does); real-data cases among them
let CPU FP32 and CUDA FP32 identity run the Pleim-Xiu LSM and the lightning options within the conditions those cases
run (see the release notes' [Changed](docs/RELEASE_NOTES.md#changed)); and the cases together cover most option values
that before only FP64 cases set (in 1.8.2, 11 individual values remained on the FP32 `--unproven` list, 164 in 1.8.1; 11 paired
values were listed separately and 16 accepted values had no active case), and a
three-domain nest lets them run epssm away from 0.1. `cppwrf-check --suggest` proposes low-cost namelist edits, found
within a bounded search, that pass the build's verification checks. It also fixes `damp_opt = 1` in CPU FP32 and CUDA FP32 identity, the reading of REAL namelist
values in FP32, per-domain `auxhist22` / `auxhist23` intervals, SPP coefficients from the input files, `cppwrf_ndown`'s `DT`
and `iofields_filename`, observation nudging's diffusion switch and MYNN's `icloud_bl` > 1, and refuses more
configurations: unverified ones unless `allow_unverified` is set (decomposed nests outside the tested layout, BEP with
BouLac resumed, `cppwrf_ndown` ones) and values WRF stops on in grid and spectral nudging; see the
[release notes](docs/RELEASE_NOTES.md) and the [changelog](CHANGELOG.md#182-2026-12-11).

Version 1.8.1 is a fix release: the FP32 builds check option values against `data/verified_options.txt` (the
rule as it stands now: [Option values of the FP32 builds](docs/USER_GUIDE.md#option-values-of-the-fp32-builds)), and 18 new CPU FP32 cases cover 71 option values that had no CPU FP32 or CUDA FP32 identity case
before; see the [changelog](CHANGELOG.md#181-2026-12-07).

Version 1.8.0 adds the RRTMG aerosol options `aer_opt = 2` and `aer_opt = 3` (the latter with `mp_physics = 28`,
FP64), the aerosol-aware Thompson on two-way nests from `real.exe`'s inputs (`wif_input_opt = 1`), surface analysis
nudging (`grid_sfdda = 1`), `cppwrf_ndown` (WRF's `ndown.exe`, offline one-way nesting) and FP32 identity cases
against WRF real\*4 (243 CPU FP32 cases, 67 of them new). Only combinations of schemes and features that the suite
covers run now (`cppwrf.allow_unverified` runs others with marked files; the check is not a comparison of the run
itself with WRF), the documentation's claims are checked against the suite cases, and
`tools/verify/verify_my_machine.sh` repeats the comparison with WRF on your own machine. The CUDA FP32 identity build
runs the RRTMG longwave in a faster form (same outputs); the fast CUDA FP32 build is deprecated. See the
[changelog](CHANGELOG.md#180-2026-12-05).

Version 1.7.4 added the NOAA/GSL orographic drag (`gwd_opt = 3`, `gwd_diags`), the Shin-Hong PBL (`bl_pbl_physics =
11`; references from WRF 4.8.0 with the fix of WRF PR #2376), BEP+BEM (`sf_urban_physics = 3`), BEP with BouLac and
BEP / BEP+BEM restarts, the RRTMG options `icloud` 2 / 3, `swint_opt = 1` and `aer_opt = 1`, the 3-D PWP ocean
(`sf_ocean_physics = 2`) and SMS-3DTKE (`km_opt = 5`), each on one domain, in FP64 and (except BEP with BouLac)
FP32. It also followed WRF's tie operand of `MAX(tke, tke_seed)` with `km_opt = 2`, and in the CUDA FP64 and FP32 identity
builds ran Kain-Fritsch on a second stream beside the surface and PBL schemes (same outputs). See the [changelog](CHANGELOG.md#174-2026-12-04).

Version 1.7.3 added the adaptive time step on a two-way nest (`adaptation_domain = 1`), nests initialised through
input stream 2 (`fine_input_stream = 2`), moving nests with WRF's CONUS and tropical physics suites (FP64), the
Ferrier-Aligo microphysics on a two-way nest and in FP32, the 1-D ocean mixed layer (`sf_ocean_physics = 1`), the
lightning diagnostics (`lightning_option` 1, 2, 3, 11; FP64, one domain) and the BEP urban canopy model
(`sf_urban_physics = 2` with Noah and YSU, one domain). See the [changelog](CHANGELOG.md#173-2026-12-03).

Version 1.7.2 added implicit-explicit vertical advection (`zadvect_implicit = 1`), digital filter initialisation
(`dfi_opt = 2, 3`, FP64), stochastic physics (`skebs`, `sppt`, `rand_perturb`, `spp`, FP32 builds), LES nests
without a PBL scheme under a PBL parent, restarts with the single-layer UCM, FP32 identity for a three-domain case
whose innermost time step WRF real\*4 rounds (N3T20), and `nwp_diagnostics` / `p_lev_diags` / `z_lev_diags` in more
configurations (Thompson, tiles and MPI ranks, two-way nests, restarts). See the
[changelog](CHANGELOG.md#172-2026-12-03).

Version 1.7.1 added FP32 identity for the CLM lake model and the single-layer UCM, on one domain and on two-way
nests, followed the operand WRF's compiled code returns from MIN / MAX on a signed-zero tie or a NaN at more sites,
and made the YSU and WSM6 GPU kernels lighter with identical results. See the
[changelog](CHANGELOG.md#171-2026-12-02).

Version 1.7.0 added the Ferrier-Aligo (`mp_physics = 5`) and Goddard 4-ice (`mp_physics = 7`) microphysics and the
Pleim-Xiu LSM (`sf_surface_physics = 7`) in FP64, FP32 identity for RUC, NSSL and P3 and for two-way nests with Lin,
WDM5/6, aerosol-aware Thompson, Noah-MP, RUC, NSSL and P3, and two-GPU runs verified at v1.7. See the
[changelog](CHANGELOG.md#170-2026-12-01) for restrictions and case results.

## How it is verified

Verification requires a case that reaches the selected code and fails when that code is deliberately changed.
[STATUS.md](docs/STATUS.md) lists current gaps in FP64 coverage and the FP32 values refused without
`cppwrf.allow_unverified`. The [1.8.2 limitations](docs/RELEASE_NOTES.md#known-issues-and-limitations)
qualified claims for 16 FP32 and 17 FP64 values. In 1.8.3 targeted cases reached some of the 16 FP32 values.
The remaining unproven FP32 values returned to the `--unproven` list.

- **Column and kernel tests** (`tests/phys`, `tests/dyn`, `tests/nest`): most schemes and kernels run on the same
  inputs in C++ and in WRF's own compiled Fortran objects, and the outputs must be bit-identical (the others, as
  RRTMG, are checked by the model runs).
- **Model runs and restart checks** (`tests/verify/wrf_suite.py`) cover real-data cases, idealized cases, nests
  and restarts. Most run for 3 steps to 1 h; 24 h and 72 h forecasts run separately (`--slow`). The release results
  and reference builds are in [STATUS.md](docs/STATUS.md). The exact suite comparisons use tolerance 0. Historical
  Straka RMS tests and fast CUDA FP32 use their own tolerances.
- **WRF output files:** The file checks compare values, attributes and metadata, including runs resumed from WRF restart files.

To be bit-identical, the port must repeat WRF's arithmetic exactly. That means the order of every sum, the
constants gfortran folds, the halo schedule, and the glibc vector math (libmvec) that gfortran calls. On the
GPU, CPPWRF runs a device port of the same glibc functions and turns FMA contraction off. The CPU result is
the same on Intel and AMD processors (`CPPWRF_PORTABLE_LIBMVEC`). On x86-64 the FP32 builds carry glibc 2.41's
float functions in the executable, so their result does not depend on the host's glibc version.

## Performance

**Full-node benchmark (2026-12-07).** GNU WRF v4.8.0 on one whole two-socket CPU node against CPPWRF 1.8.1
(`62a5e233`) on one GPU, on the same cases and inputs. It ran the runner and timing of
[tools/bench/PROTOCOL.md](tools/bench/PROTOCOL.md) (`tools/bench/paper_run.py`), whose protocol is written for the
earlier 24-core benchmarks, with these changes: the whole CPU node below, a tuned real\*8 build, an explicit
near-square WRF MPI process grid (`nproc_x` x `nproc_y`) per layout, the cases M15 and L15, and the repetitions below:

- **WRF:** a Google Cloud `c3-highcpu-176` spot VM: 2 x Intel Xeon Platinum 8481C (Sapphire Rapids, 2.7 GHz), 88
  cores / 176 vCPUs, 4 NUMA nodes. WRF v4.8.0 with gfortran 14.2 and MPICH 4.2.1: real\*4 and real\*8, each with
  the stock flags (`-O2 -ftree-vectorize -funroll-loops`) and with `-O3 -march=native -funroll-loops`, each built
  dmpar (for the MPI-only layouts) and dmpar + smpar (for the MPI x OpenMP layouts). Per case and build, the
  fastest of eight layouts over the whole node (MPI only with 44, 88 or 176 ranks; MPI x OpenMP 88 x 2, 44 x 2,
  44 x 4, 22 x 4, 11 x 8), screened with two short runs each: 88 ranks x 2 threads
  for real\*4 and 44 x 4 for real\*8 in every case. The spot VM was preempted once, so the timed WRF runs come from
  two VMs of the same type (their per-VM medians agree within 8 %).
- **CPPWRF:** one NVIDIA RTX PRO 6000 Blackwell Server Edition (sm_120, 600 W power limit) on Modal, nvcc 13.1.115,
  4 host threads; the CUDA FP32 identity and CUDA FP64 builds.
- **Measured:** time only (no cost or energy figures here). Steady stepping: milliseconds per domain-1 time step
  after start-up with history output off, median of the timed runs (3 or 4 for WRF, 3 for CPPWRF; warm-up runs
  excluded). Whole run: launch-to-exit wall time with a history frame every simulated hour (NetCDF-4, deflate level 2
  in both models), median of 2 runs. The WRF columns give the faster of the stock and the `-O3 -march=native` build
  of that precision. Intel, AMD and NVIDIA Fortran compilers, WRF's I/O quilting, parallel NetCDF and runs over
  several nodes were not measured.

- **C1:** 119 x 89 x 44 at 15 km (0.47 M cells), WSM6, Kain-Fritsch, YSU, revised MM5 surface layer, Noah, RRTMG
  with radiation every 15 min, 24 h.
- **C2:** the same physics on 359 x 269 x 44 at 15 km (4.25 M cells), 6 h in daylight.
- **C3:** C1 with Morrison two-moment microphysics and radiation every minute, 6 h.
- **C4:** C1 with a two-way 5 km nest (120 x 90 x 44) and radiation every minute, 6 h.
- **M15:** 239 x 179 x 44 at 15 km (1.88 M cells), P4's physics with radiation every 15 min, 1 h.
- **L15:** C2's domain (359 x 269 x 44, 4.25 M cells), P4's physics with radiation every 15 min, 1 h.

| Case | WRF real\*4, ms/step | CPPWRF CUDA FP32 identity, ms/step | speed-up | WRF real\*8, ms/step | CPPWRF CUDA FP64, ms/step | speed-up | whole run with hourly history, speed-up FP32 identity / FP64 |
|---|---|---|---|---|---|---|---|
| C1 | 35.1 (`-O3`) | 5.8 | 6.0x | 50.6 (`-O3`) | 19.9 | 2.5x | 7.0x / 3.9x |
| C2 | 255.8 (`-O3`) | 38.0 | 6.7x | 429.4 (`-O3`) | 145.3 | 3.0x | 7.8x / 4.6x |
| C3 | 95.5 (`-O3`) | 21.6 | 4.4x | 123.7 (`-O3`) | 69.6 | 1.8x | 4.5x / 2.2x |
| C4 | 309.5 (`-O3`) | 38.3 | 8.1x | 400.7 (`-O3`) | 132.4 | 3.0x | 7.4x / 3.2x |
| M15 | 89.7 (`-O3`) | 14.3 | 6.3x | 167.5 (`-O3`) | 55.6 | 3.0x | 4.1x / 3.7x |
| L15 | 204.9 (stock) | 32.1 | 6.4x | 377.0 (`-O3`) | 122.2 | 3.1x | 4.9x / 4.1x |

`-O3` is the `-O3 -march=native -funroll-loops` build, "stock" the stock flags. The figures are CPPWRF 1.8.1's;
1.8.2's acoustic-step and Kain-Fritsch speed-ups ([release notes](docs/RELEASE_NOTES.md)) are not in them. This is
one GPU against one CPU
node, with GNU compilers only.

### Earlier benchmarks

These measured one GPU against a 24-core / 48-vCPU slice of an AMD EPYC 9B45 (one Google Colab G4 runtime), not a
full node. WRF v4.8.0 is GNU (gfortran 14.2, MPICH) at the fastest of eight screened MPI or MPI + OpenMP layouts per
case, with the stock flags or, as "tuned", real\*4 with `-O3 -march=native -funroll-loops`; the cases are C1-C4
above.

![Steady-stepping speed-up of CPPWRF 1.6.1 on one RTX PRO 6000 Blackwell against GNU WRF v4.8.0 on 24 EPYC 9B45 cores, cases C1-C4](docs/img/speedup_v161.svg)

**CPPWRF 1.6.1** (`418e0e60`, nvcc 13.1.115, 4 host threads, median ms per step of 5 timed runs), divided into the
WRF medians of the v1.2.1 session (WRF not re-run; another VM of the same type):

| Case | CUDA FP32 identity, ms/step | vs WRF real\*4 | vs tuned WRF real\*4 | CUDA FP64, ms/step | vs WRF real\*8 |
|---|---|---|---|---|---|
| C1 | 7.7 | 6.04x | 5.31x | 25.2 | 2.89x |
| C2 | 42.8 | 11.18x | 9.99x | 150.4 | 5.60x |
| C3 | 25.9 | 7.60x | 5.85x | 80.2 | 3.01x |
| C4 | 51.9 | 9.66x | 7.75x | 154.4 | 4.56x |

**The v1.3.0 paper benchmark** (`9f9bb77`) measured WRF and CPPWRF in the same session. Seconds of steady stepping per
simulated hour (unrounded `step_s` medians of its `runs.csv` and `summary.json`; speed-ups against WRF real\*4 for FP32
and WRF real\*8 for FP64):

| Case | WRF real\*4 | WRF real\*8 | CPPWRF GPU FP32 (fast) | CPPWRF GPU FP64 | CPPWRF CPU FP64 |
|---|---|---|---|---|---|
| C1 | 2.90 | 4.36 | 0.46 (6.33x) | 1.54 (2.83x) | 5.49 |
| C2 | 28.60 | 50.38 | 2.78 (10.28x) | 9.16 (5.50x) | 49.83 |
| C3 | 11.77 | 14.43 | 1.61 (7.31x) | 5.00 (2.89x) | 11.99 |
| C4 | 30.00 | 39.63 | 3.32 (9.05x) | 9.78 (4.05x) | 36.05 |

GPU FP32 identity ran 5.36x to 10.07x faster than WRF real\*4 there, and took 2.1 to 18.0 % longer than fast FP32
(identity time / fast time - 1). CPPWRF's CPU FP64 build runs at about WRF real\*8's speed (0.79x to 1.20x in this
table); the speed-up comes from the GPU. These are one GPU against a 24-core slice, not against a full two-socket node.
Peak GPU memory, history output and NetCDF-4 compression are covered in [docs/FAQ.md](docs/FAQ.md#how-big-a-domain-fits)
and [docs/PERF.md](docs/PERF.md).

## Build

```bash
# CPU, FP64 (compared with WRF real*8)
cmake -S . -B build-cpu -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON
cmake --build build-cpu -j "$(nproc)"

# NVIDIA GPU, FP32 identity (compared with WRF real*4); -DCPPWRF_DOUBLE=ON for FP64
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF
cmake --build build -j "$(nproc)"
```

You need a C and a C++20 compiler (GNU on x86-64 Linux is the verified toolchain), CMake 3.24 or later, OpenMP,
NetCDF-C and zlib development headers; HDF5 C headers for parallel NetCDF-4 compression; for GPU builds CUDA 12.1 or
later and an NVIDIA GPU of compute capability 7.0 or later. The Python tools use `numpy` and `netCDF4`. An AMD HIP /
ROCm build (`-DCPPWRF_ENABLE_HIP=ON`, [docs/HIP.md](docs/HIP.md)) was last compiled in full for 1.3.0 (ROCm 6.4.1), not for
1.8.6, and has not been run on AMD GPUs; ARM64
hosts are not verified. The other builds (CPU FP32, fast GPU FP32, MPI), `cmake --install` and the self-test are in
[docs/INSTALL.md](docs/INSTALL.md). `ctest --test-dir build-cpu -L unit --output-on-failure` runs the unit tests.

## Run

In a WRF run directory, use `cppwrf run` as shown above. To use a specific source build, pass its absolute path
with `cppwrf-run --exe`. The low-level interface translates `namelist.input` with `tools/wrf2cppwrf.py` and
starts the model with `cppwrf run.ini`. See [USER_GUIDE.md](docs/USER_GUIDE.md) for that workflow.

## Documentation

- [docs/USER_GUIDE.md](docs/USER_GUIDE.md): building, the way from WPS to wrfout, the translator, every supported
  and rejected option, nests, GPU runs, restarts, output streams, configuration keys
- [CHANGELOG.md](CHANGELOG.md), [docs/RELEASE_NOTES.md](docs/RELEASE_NOTES.md): versions and the verified scope of
  each release
- [docs/STATUS.md](docs/STATUS.md): what is ported, how it is verified, every case and result
- [docs/PERF.md](docs/PERF.md): the benchmark against WRF, the GPU profile and the performance roadmap
- [docs/FP32_IDENTITY.md](docs/FP32_IDENTITY.md): verified FP32 cases and the reference builds
- [docs/FP32_ACCURACY.md](docs/FP32_ACCURACY.md): how close the fast GPU FP32 build is to WRF real\*8, against stock
  WRF real\*4
- [docs/PHYSICS_SUITE.md](docs/PHYSICS_SUITE.md), [docs/PHYSICS_DRIVER.md](docs/PHYSICS_DRIVER.md),
  [docs/PHYSICS_INTERFACE.md](docs/PHYSICS_INTERFACE.md): the physics port
- [docs/NESTING.md](docs/NESTING.md), [docs/NEST_NUMERICS.md](docs/NEST_NUMERICS.md): nesting
- [docs/REAL.md](docs/REAL.md): `cppwrf_real`
- [docs/MPI.md](docs/MPI.md): MPI runs, tiles and two GPUs; [docs/HIP.md](docs/HIP.md): the AMD HIP build (not compiled
  for 1.8.6, never run on AMD GPUs)
- [docs/FAQ.md](docs/FAQ.md) and [docs/GLOSSARY.md](docs/GLOSSARY.md)

## Contributing

Bug reports, questions and requests for WRF options go to the issue tracker, with its templates. See
[CONTRIBUTING.md](CONTRIBUTING.md) for how changes are tested, [SECURITY.md](SECURITY.md) for reporting security
problems, and the [Code of Conduct](CODE_OF_CONDUCT.md).

## License

Copyright (C) 2026 Ömer Kaan Yılmaz. CPPWRF's own code and ports of public-domain WRF modules are licensed
under [GPL-3.0-or-later](LICENSE). The ports of AER RRTMG/RRTM and UCAR Noah-MP keep their upstream terms, as in WRF:
copies that contain them may be used, changed and passed on free of charge but not sold (GPLv3 section 7 additional
permission). See the WRF, FFTPACK5, wrf-python, glibc and CORE-MATH notices in [NOTICE.md](NOTICE.md) and
[docs/LICENSING.md](docs/LICENSING.md).

WRF is developed by NCAR/MMM and its partners. CPPWRF is an independent port by Ömer Kaan Yılmaz (Türkiye),
developed with help from AI coding assistants, and is not affiliated with or endorsed by NCAR or UCAR. Contact:
[omer@cppwrf.org](mailto:omer@cppwrf.org).
