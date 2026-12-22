# CPPWRF: frequently asked questions

### Is it really identical to WRF?

In verified configurations, CPU and CUDA FP64 match WRF v4.8.0 real*8 (gfortran 14.2, glibc 2.41, one process, `-r8` or `-r8 -fdefault-double-8` as noted) at tolerance 0. CPU and CUDA FP32 identity
match WRF v4.8.0 default real*4 (gfortran 14.2, glibc 2.41, one process) in the [FP32 case list](FP32_IDENTITY.md).
The comparison is exact: signed zeros must match (-0 and +0 differ), and NaN must be in the same places. WRF's output can vary with its own compiler
flags or MPI layout.

See [verification status](STATUS.md) for the current CPU and CUDA results, including failed and omitted checks.
Fast CUDA FP32 has been excluded from release GPU proofs since 1.8.0.

**Historical results for v1.8.1.** At the release commit (`62a5e233`), the full CPU CI passed (GitLab pipeline 3162090268: 1,037 suite
checks, 58 differential tests, 94 / 96 ctest tests of the CPU FP64 / FP32 builds), and so did the documented install
routes on clean machines (`install_clean.yml` run 47743927524, 5 of 5 jobs).
On GPUs, the 33 CUDA FP64 cases that reach 1.8.1's changed device `atan2` passed on an RTX PRO 6000 Blackwell
(sm_120; 18 of them also on a Colab T4, sm_75), and 22/22 CUDA FP32 identity cases on a Colab T4 (NWP1 1 h also on
sm_120), at tolerance 0; the v1.8.0 release suite's 695/695 CUDA FP64 and 248/248 CUDA FP32 identity checks on a
Colab A100 (sm_80) hold for the device code 1.8.1 did not change. Details: [1.8.1 verification](RELEASE_NOTES.md#181-verification). Most suite runs last 3 steps to 1 h;
24 h and 72 h forecasts run separately. See [release notes](RELEASE_NOTES.md) and [verification status](STATUS.md).

Run `examples/selftest/run.sh` to check your installation, then use `cppwrf-compare` to compare your own runs.
See [Check the installation](INSTALL.md#5-check-the-installation) and [Comparing your WRF run with CPPWRF](MIGRATING_FROM_WRF.md#comparing-your-wrf-run-with-cppwrf).

### Why FP32?

In the v1.3.0 paper benchmark (`9f9bb77`, Colab G4, history off, one NVIDIA RTX PRO 6000 Blackwell, AMD EPYC 9B45
with 24 cores / 48 hardware threads, stock GNU WRF v4.8.0 real*4 and real*8 at their best MPI / OpenMP layouts), the
fast GPU FP32 build (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`) is 2.9 to
3.4 times faster than GPU FP64 in steady stepping. Both FP32 builds use 60 to 70 % of FP64's peak GPU memory across
the benchmark cases. On a 359 x 269 x 44 domain (C2, 6 h run), steady stepping takes 2.78 s per simulated hour in fast
FP32, 2.84 s in identity FP32, and 9.16 s in GPU FP64. WRF real*4 at its best stock layout on the same machine
(48 hardware threads) takes 28.60 s. These figures use the history-off medians from `runs.csv` and `summary.json`.

The default `gpu-fp32` build uses FP32 identity mode. See [FP32_IDENTITY.md](FP32_IDENTITY.md) for the verified
cases. In the paper benchmark above, identity takes 2.1 to 18.0 % longer in steady stepping than fast mode
(identity time / fast time - 1). [FP32_ACCURACY.md](FP32_ACCURACY.md) documents the fast build's error norms.

### What GPU do I need?

Use an NVIDIA GPU with a driver compatible with the CUDA toolkit used to build CPPWRF (CUDA 12.1 or later). See [STATUS.md](STATUS.md) for the hardware and compiler used in release checks.
Earlier bit-identity runs include the following GPUs.

- the Tesla T4 (sm_75: v1.6.0 with CUDA 13.0.88, and two T4 in v1.7 MPI runs);
- the A100 (sm_80);
- the L4 (sm_89);
- the RTX PRO 6000 Blackwell (sm_120: v1.7.0 with CUDA 13.1.115).

A single process uses one GPU; an MPI run uses one GPU per rank (verified on two GPUs of one node). See
[MPI.md](MPI.md).

On many consumer GeForce GPUs, FP64 arithmetic throughput is 1/32 to 1/64 of FP32 throughput. Use `gpu-fp32`
on those cards when your configuration supports it. See [PERF.md](PERF.md) for measurements and [HIP.md](HIP.md)
for the AMD HIP backend, which was last compiled in full for 1.3.0 (ROCm 6.4.1) and has not been run on AMD GPUs. The CPU build uses OpenMP; the verified
CPUs are x86-64 Intel and AMD processors. A portable build (`-DCPPWRF_NATIVE=OFF`) also compiles for older x86-64
(SSE2) and aarch64, which are not verified.

### How big a domain fits?

On the GPU, the domain has to fit in the GPU's memory. Measured peaks with full physics (the P4 set: WSM6, Kain-Fritsch, YSU, revised MM5 surface layer, Noah, RRTMG) on
an RTX PRO 6000 Blackwell
in the v1.3.0 paper benchmark (`9f9bb77`), from the history-off `mem_used_peak_mib` medians in `runs.csv`:

| Domain | FP32 (identity, default) | FP32 (fast) | FP64 |
|---|---|---|---|
| 119 x 89 x 44 (0.47 M cells) | 6.1 GiB (6209 MiB) | 6.1 GiB (6205 MiB) | 8.8 GiB (9051 MiB) |
| the same with a 120 x 90 x 44 nest | 7.0 GiB (7191 MiB) | 7.0 GiB (7187 MiB) | 10.4 GiB (10667 MiB) |
| 359 x 269 x 44 (4.25 M cells) | 16.5 GiB (16935 MiB) | 16.5 GiB (16931 MiB) | 27.5 GiB (28115 MiB) |

Part of each peak is a stack reserve: CUDA reserves a kernel's local arrays for every thread the GPU can hold at
once, so a larger GPU reserves more.
The benchmark's `CPPWRF_MEMINFO` warm-up logs give 3018 MiB in FP32 and 2965 MiB in FP64 on the RTX PRO 6000.
See [GPU memory](USER_GUIDE.md#gpu-memory) for the work buffer limits.
From the difference between the two single-domain grids above (359 x 269 x 44 and 119 x 89 x 44), peak memory grows by about 2.9 KiB per cell
in FP32 and 5.2 KiB in FP64.

`cppwrf-fit namelist.input` estimates the memory and the run time of your namelist on your machine. On the CPU, the
limit is the machine's RAM. All verified MPI and tile (`run.tiles`) layouts ran on one node. CUDA FP64 and CUDA FP32 identity checks covered up to two GPUs on one node. See [MPI.md](MPI.md).

### Can I use my WRF namelist?

Yes, as it is. Run `cppwrf-check namelist.input` in your run directory. It lists every option as ported, ignored
(no effect in this configuration, in WRF or in CPPWRF), or not ported, with the reason and a suggestion. Then run `cppwrf-wrf` instead
of `wrf.exe`. An option without a port always stops the run at start-up with a clear message; it is never ignored
silently. `physics_suite` and its `-1` values (take the suite's scheme) work as in WRF.

### What is not ported?

- WRF-Chem, WRF-Hydro, WRF-Fire, WRFDA; stochastic physics (`sppt`, `skebs`, `rand_perturb`, `spp`) in the FP64
  builds, on nests or with tiles / MPI ranks (it is ported in the FP32 builds on one real-data domain);
- moving nests beyond a single nest of domain 1 (prescribed moves and vortex following of a nest of domain 1 are
  ported), vertical nest refinement;
- the urban canopy models with land surface models other than Noah, BEP / BEP+BEM (`sf_urban_physics = 2` / `3`) on
  nests, BEP with a PBL other than YSU or BouLac, BEP+BEM with a PBL other than YSU, BEP+BEM's green roofs and roof PV panels; the lake model
  (`sf_lake_physics = 1`) with land surface models other than Noah / Noah-MP, on FP32 nests with an LSM other than Noah, or with
  WRF's lake depth in use (`LAKE_DEPTH_FLAG = 1` and `use_lakedepth = 1`); the lake model and the UCM on moving nests;
- either ocean model without the revised MM5 surface layer, the 1-D mixed layer without Noah or Noah-MP,
  or the 3-D PWP ocean without Noah. The ocean mixed layer on nests runs in FP64 with `oml_hml0` > 0, the 3-D PWP ocean on one
  domain without tiles / MPI ranks, from the OM_\* fields of WRF's real.exe;
- the schemes outside the ported list; Goddard 4-ice only in FP64 on one domain; the Pleim-Xiu LSM on one domain; Ferrier-Aligo with more than one nest;
- Noah-MP's options outside the listed values;
- spectral nudging in FP64, on nests or with domain decomposition; observation nudging on grids other than Lambert
  conformal or with tiles / MPI ranks;
- the adaptive time step with more than two domains, a one-way nest or `adaptation_domain` > 1 (a two-way nest
  with `adaptation_domain = 1` is ported);
- I/O forms other than NetCDF, WRF's I/O quilting and parallel NetCDF.

[MIGRATING_FROM_WRF.md](MIGRATING_FROM_WRF.md) lists every ported value, generated from the translator, and [STATUS.md](STATUS.md) keeps the
list of what is missing. Requests for a WRF option use the "feature request" issue template.

### Does it work with WPS, real.exe and my post-processing?

Yes:

- WPS is unchanged.
- `cppwrf-realexe` supports land surface schemes 0, 1, 2 and 4 with `surface_input_source = 3`. Use WRF's
  `real.exe` for RUC, Pleim-Xiu, lake or urban inputs, or other surface input sources. See
  [REAL.md](REAL.md#not-covered).
- The wrfout files are WRF's, so wrf-python, NCL, UPP and ncview read them.
- The `cppwrf` Python package ([PYTHON.md](PYTHON.md)) reads them too, with a few standard diagnostics.

### Does the CPU result depend on the number of threads?

No. Every kernel writes its own grid points, and the few sums over the domain use a fixed order regardless of the thread
count. `cpu-fp64` with 1 thread and with 48 threads gives the same bits.

### Can I restart a run?

Yes, as in WRF. `restart_interval` writes `wrfrst_d0N_<date>` files, and `restart = .true.` with the start date of
a restart file resumes from it. WRF's and CPPWRF's restart files are interchangeable: a `cpu-fp64` run resumed
from a WRF restart file matches the corresponding WRF v4.8.0 run in the verified FP64 cases
(one process, gfortran 14.2, glibc 2.41, `-r8` with case-specific flags).

### Why aim for bit-identity in a chaotic model?

Not because the last bit matters to a forecast: in a real case, last-bit differences grow and become ordinary forecast
spread within hours ([FP32_ACCURACY.md](FP32_ACCURACY.md)). Bit-identity is a test method. A port of this size can
hide a wrong index, sign or initialization inside that spread when it is checked against tolerances; at tolerance 0
against a fixed WRF build, such a defect shows up in the first steps where it acts. It also lets every later change be
checked the same way. The price on the GPU is small in FP64 and, in FP32, 2.1 to 18.0 % longer steady stepping than
fast mode in the v1.3.0 benchmark cases. Fast mode (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`) is available when WRF's exact
real*4 bits are not needed; it is deprecated in 1.8.0 and will be removed in 1.9.0 (excluded from GPU proofs since 1.8.0).

### Does it match WRF built with Intel Fortran, or WRF run with MPI?

Not bit for bit. The reference is WRF v4.8.0 built with gfortran 14.2 and glibc 2.41, run as one process; WRF's own
results change in the last bits with the compiler, its flags, the CPU vendor's vector math and the MPI layout.
Against another WRF build, expect differences of the kind two WRF builds show between themselves: last-bit
differences that grow like forecast spread. `cppwrf-compare` measures them on your case. CPPWRF's own MPI
and tile runs give the same bits as its single-process runs in the tested layouts ([MPI.md](MPI.md)).

### How fair is the GPU speed-up?

The headline figures (benchmark of 2026-12-07, CPPWRF 1.8.1) compare one NVIDIA RTX PRO 6000 Blackwell (on Modal)
with GNU WRF v4.8.0 (gfortran 14.2, MPICH 4.2.1) on a full two-socket CPU node: a Google Cloud `c3-highcpu-176`,
2 x Intel Xeon Platinum 8481C, 88 cores / 176 vCPUs. WRF ran at its fastest of eight screened MPI / OpenMP layouts
over the whole node, and each WRF column takes the faster of its stock (`-O2 -ftree-vectorize -funroll-loops`) and
tuned (`-O3 -march=native -funroll-loops`) builds. In steady stepping (history off) CUDA FP32 identity ran 4.4x to
8.1x faster than WRF real\*4 and CUDA FP64 1.8x to 3.1x faster than WRF real\*8 on six real-data cases; whole runs
with hourly NetCDF-4 history: 4.1x to 7.8x and 2.2x to 4.6x. Intel, AMD and NVIDIA Fortran compilers, WRF's I/O
quilting, parallel NetCDF and runs over several nodes were not measured. The cases are 15 km domains (C4 with a 5 km
nest), two of them with radiation every minute, not the community CONUS benchmarks. The conditions and absolute
times are in the README's [Performance](../README.md#performance) section, with the tables of the earlier benchmarks
(v1.6.1, v1.3.0), which compared one GPU with a 24-core / 48-vCPU slice of an AMD EPYC 9B45 (one Colab G4) rather
than a full node. [PERF.md](PERF.md) has the v1.3.0 benchmark and older measurements in detail, and
`tools/bench/PROTOCOL.md` the runner and timing protocol of the 24-core benchmarks. `cppwrf-bench` measures this machine.

### Is the CPU build faster than WRF?

No. CPPWRF's CPU FP64 build ran at 0.79x to 1.20x the speed of stock WRF real*8 in the v1.3.0 benchmark cases. The CPU
build is the reference for the GPU builds, a test target and a fallback without a GPU; the speed-up comes from the GPU.

### Does it scale to several GPUs or nodes?

Verified so far: MPI runs on one machine with up to 48 CPU ranks, and CUDA FP64 and FP32 identity runs on two GPUs of
one node (two Tesla T4, 1x2 layout: 1.87x to 2.00x one T4's steady-stepping speed on 1.9 M and 4.3 M cell domains). More than two
GPUs, several nodes and GPU-aware MPI use the same code but have not been run. Rank 0 gathers and writes the output.
See [MPI.md](MPI.md).

### Does it run on AMD GPUs or ARM CPUs?

Not verified: the HIP (ROCm) build was last compiled in full for 1.3.0 (ROCm 6.4.1), not for 1.8.6, and has never
run on an AMD GPU ([HIP.md](HIP.md)). Verified runs use NVIDIA
GPUs through CUDA and x86-64 CPUs. ARM64 hosts are not verified.

### Why C++20 / CUDA instead of OpenACC or OpenMP offload on WRF's Fortran?

Directive-based ports keep WRF's Fortran and so follow upstream changes more easily, which is a real advantage. CPPWRF
chose one C++20 / CUDA source tree for direct control over what bit-identity needs on the GPU: no contraction of
multiply-adds, a device port of glibc's math functions, the memory layout of the column work arrays, and fused
launches and CUDA graphs. It builds with GCC for the CPU and nvcc for NVIDIA GPUs. The cost is a separate code base
that has to port WRF's changes by hand.

### Which WRF version does it follow, and who maintains it?

CPPWRF follows WRF-ARW v4.8.0. A new WRF release has to be ported and verified again against a new WRF reference
build; it is not merged automatically. CPPWRF is an independent project maintained by Ömer Kaan Yılmaz, not
affiliated with or endorsed by NCAR or UCAR. The source, the verification harness, the scripts that build the WRF
references and the release archives on Zenodo are public, so a release can be pinned, checked and forked.

### How was it developed, and why should I trust it?

CPPWRF was developed with help from AI coding assistants. It does not ask to be trusted on review alone: each ported
scheme is compared bit for bit with WRF v4.8.0's own compiled Fortran objects (`ctest -L diff`) and in whole-model
runs at tolerance 0, with bounds, uninitialized-memory and `compute-sanitizer` checks in addition
([STATUS.md](STATUS.md#verification-method)). Branches that the cases do not reach can still hide bugs, so the
[FP32 option rule](USER_GUIDE.md#option-values-of-the-fp32-builds) refuses unverified values unless
`cppwrf.allow_unverified` is set. FP64 does not apply this rule. Unported options stop the run even with the override. The model description paper is submitted,
not yet peer-reviewed. You can check CPPWRF on your own case: run `examples/selftest/run.sh`, then compare your WRF
output with CPPWRF's using `cppwrf-compare`
([Comparing your WRF run with CPPWRF](MIGRATING_FROM_WRF.md#comparing-your-wrf-run-with-cppwrf)).

### Why WRF, when NCAR is moving to MPAS?

MPAS-Atmosphere is NCAR's next-generation model. Many regional workflows, WPS setups, tested namelists and physics
choices are built on WRF-ARW and will be used for years. CPPWRF is for those runs: the same namelist, input and output
files, on a GPU.

### Can I use it commercially?

CPPWRF is GPL-3.0-or-later. The ported AER RRTMG / RRTM and UCAR Noah-MP code keeps its upstream terms, as in WRF:
copies that contain it may be used, changed and passed on free of charge but not sold. Read [NOTICE.md](../NOTICE.md)
and [LICENSING.md](LICENSING.md) for the details.

### How do I report a bug?

Open an issue at <https://github.com/Xassemblianist/CPPWRF/issues> with the "bug report" template. Include:

- the CPPWRF version and commit (`cppwrf --version`);
- the build flags, the compiler and the CUDA version;
- the GPU or CPU;
- your `namelist.input`, the output of `cppwrf-check namelist.input`, and `rsl.error.0000`.

If CPPWRF and WRF differ on the same case, say how WRF was built and run (real*4 or real*8, the compiler, MPI or not),
and include the output of `cppwrf-compare`. A small case that shows the problem in a few steps helps the most.
Report vulnerabilities through [GitHub private vulnerability reporting](https://github.com/Xassemblianist/CPPWRF/security/advisories/new) or email [omer@cppwrf.org](mailto:omer@cppwrf.org). See [SECURITY.md](../SECURITY.md).
