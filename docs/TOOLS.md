# CPPWRF user tools

Besides the drop-ins `cppwrf-wrf`, `cppwrf-realexe` and `cppwrf-check` ([QUICKSTART.md](QUICKSTART.md),
[MIGRATING_FROM_WRF.md](MIGRATING_FROM_WRF.md)), an installation has tools for checking results, planning runs and using the output. All are
part of the `cppwrf` Python package ([PYTHON.md](PYTHON.md)) and need only `numpy` and `netCDF4`. `--help` lists every
option. A bash completion for all the tools is installed in `share/bash-completion/completions`; from a source tree,
`source tools/completion/cppwrf.bash`.

## cppwrf-check --suggest: from your namelist to a verified configuration

```bash
cppwrf-check namelist.input --suggest                       # for the CPU FP64 build (cpu_dp)
cppwrf-check namelist.input --suggest --build cuda_sp_id    # for the CUDA FP32 identity build
cppwrf-check namelist.input --suggest --build cpu_sp --write namelist.verified --pick 1
```

A build runs a namelist without `allow_unverified` only when the build's checks accept it: its combination of physics
schemes and composition features (nests, restart, DFI, adaptive time step, ...), and in the FP32 builds its other
option values, against `data/verified_combos.txt` and `data/verified_options.txt`; the rules are stated in
[USER_GUIDE.md](USER_GUIDE.md#verified-combinations) ("Verified combinations" and
["Option values of the FP32 builds"](USER_GUIDE.md#option-values-of-the-fp32-builds)). `--suggest` lists low-cost sets of namelist edits, found
within a bounded search, that turn your namelist into one that passes the build's verification checks. For each set it prints the edits (group, key, domains,
old value -> new value) and the suite cases that verify the result.

How it searches:

- options that CPPWRF does not port at all (WRF's Goddard radiation, `kfeta_trigger = 2`, the adaptive time step
  on more than two domains, ...) are set to a value that the translator ports. Unported physics schemes are
  replaced by the search below;
- the physics on each domain is replaced by a set of schemes that has run together in a suite case, using only
  schemes that the build has run with the run's features. WRF's own rules between domains are kept: microphysics,
  surface layer, land surface and radiation are the same on every domain, and PBL and cumulus are d01's or off on a
  nest. Urban, ocean and lake models are never switched on, because they need input data of their own;
- a feature can be dropped by one edit: `dfi_opt = 0`, `use_adaptive_time_step = .false.`, `num_moves = 0`,
  `restart = .false.` or `max_dom = 1`. These cost more than a scheme change;
- for an FP32 build, each option value without a real\*4 case is set to the model's default or to a value that a
  case of the build runs;
- each candidate namelist is translated again and checked with the build's rules. Only candidates that pass are
  listed.

Ranking: changing a physics scheme costs most (microphysics, cumulus, PBL, land surface 10; radiation 8; surface
layer and urban 6). The same change on further domains adds 1 each, and switching a scheme off adds 5. A set that
contains another listed set and more is not shown.

`--count N` lists N sets (default 3). `--decomposed` checks a run with tiles or MPI ranks. `--json` prints the
result as JSON. `--write OUT --pick K` writes your namelist with set K applied. Every edited line keeps its place and
ends with a `! was ...` comment; the other lines are unchanged. The exit status is 0 when the namelist is already
verified in the build or a set was found, 1 when none was found, and 2 when the file cannot be read.

An edited namelist is a different configuration from yours. The suite cases verify the edited run against WRF;
they say nothing about the physics you had. Choose the set whose physics fits your case.

## cppwrf-compare: two sets of output files

```bash
cppwrf-compare WRF_RUN_DIR CPPWRF_RUN_DIR             # every stream and domain found in both
cppwrf-compare a/wrfout_d01_2026-10-12_00:00:00 b/wrfout_d01_2026-10-12_00:00:00 -v T,U,QVAPOR
```

It uses the verification suite's comparison code (`tests/verify/exact.py`):

- frames are paired by their `Times`;
- values are identical when their bits are, except that NaN equals NaN (-0 and +0 differ);
- the global attributes and dimensions are compared too (`--no-metadata` skips that).

For each variable that differs it prints the number of frames and points that differ, max |a - b|, the RMSE over
all points, the largest distance in units in the last place, and the first differing point with both values.
`--json` writes all of it. The exit status is 0 if everything is identical, 1 if something differs, and 2 if a
stream has no common frame or nothing can be compared.

## cppwrf-bench: this machine's speed

```bash
cppwrf-bench                         # every mode installed
cppwrf-bench --modes gpu-fp32 --size 200x200x40 --json
```

It runs a built-in case through `cppwrf-wrf` in each mode: WRF's em_quarter_ss supercell (dynamics and Kessler
microphysics; no input files), 100 x 100 x 40 cells and 20 steps of 12 s by default, then the same on a quarter of
the horizontal grid. It prints, per mode:

- ns per cell and step: the model's stepping time over cells x steps;
- simulated time per wall time, for the stepping alone and for the whole run;
- peak memory: the device's memory in use (GPU modes, from `CPPWRF_MEMINFO`) or the process's peak RSS (CPU modes);
- the ratio to [PERF.md](PERF.md)'s dynamics-only case R1 on the reference machine. R1 is a real-data case, so the ratio
  is indicative.

The results are saved in `~/.cache/cppwrf/bench.json` (`--save`, `--no-save`) for `cppwrf-fit`. Run it on an idle
machine with the thread count you will use (`--threads`, or `OMP_NUM_THREADS`). Small grids cost more per cell, so
benchmark at a size near your runs' if they are much larger than the default.

## cppwrf-fit: will a run fit, and how long will it take?

```bash
cppwrf-fit namelist.input                            # every mode cppwrf-bench measured
cppwrf-fit --grid 359x269x44 --steps 60 --dt 60 --physics full --radt 15
```

From the namelist it takes each domain's cells, its time step (with `parent_time_step_ratio`), the run length, the
physics options and `radt`. With the bench results it estimates, per mode:

- **memory:** the bench's memory per cell times the cells of all domains, plus the bench's fixed part. With full
  physics (any radiation, PBL, surface or cumulus scheme, or a `physics_suite`), the memory per cell is scaled by
  [PERF.md](PERF.md)'s full-physics over dynamics-only ratio, and on the GPU the stack reserve by its ratio as well;
- **time:** the bench's ns per cell and step times each domain's cells and steps, times the cost of the physics
  relative to the dynamics. That cost is [PERF.md](PERF.md)'s: the P4 case calls the radiation every step, P4R15 every
  15th; other radt values are interpolated by the fraction of steps that call it. The bench's start-up time is
  added;
- **verdict:** "fits" below 85 % of the GPU's memory (GPU modes) or of the host's available memory (CPU modes),
  "tight" below 100 %, else "does not fit". The exit status is 0 if any mode fits or is tight, 1 if none does,
  2 for an error.

History output, reading the input files and restart files are not in the estimate.

### Accuracy

Measured on an Intel i7-10750H (4 threads), CPU FP64: `cppwrf-bench` at its default size, then em_quarter_ss runs of
four other sizes against `cppwrf-fit`'s estimate for them:

| Grid | Steps | Time: estimate / measured | Peak RSS: estimate / measured |
|---|---|---|---|
| 60 x 60 x 30 | 40 | 6.8 s / 6.6 s (+2 %) | 246 / 288 MiB (-15 %) |
| 150 x 150 x 40 | 20 | 26.8 s / 27.4 s (-2 %) | 1597 / 1589 MiB (+0 %) |
| 200 x 200 x 40 | 15 | 35.6 s / 35.5 s (+0 %) | 2790 / 2507 MiB (+11 %) |
| 250 x 250 x 50 | 10 | 46.3 s / 52.2 s (-11 %) | 5391 / 5283 MiB (+2 %) |

So for the dynamics and microphysics the time is within about 10 % and the memory within about 15 %, the largest
errors on the smallest and largest grids. These runs check the scaling with the grid only. The physics factors come
from [PERF.md](PERF.md)'s measurements of one physics suite (KF, WSM6, YSU, Noah, RRTMG) on the reference machine, and
other schemes cost differently. With physics the estimate rests on those factors and has not been checked
against runs on another machine, so take it as a guide. On the
CPU the physics memory factor is the GPU FP64 one (not measured on the CPU). The GPU modes use the same method but
have not been measured against estimates yet.

## cppwrf-post: forecaster fields as NetCDF and GRIB2

```bash
cppwrf-post run/wrfout_d01_* -o post --format both -j 4
```

Surface, pressure-level and height fields (2 m temperature and humidity, earth-relative wind, MSLP, precipitation
and its type, clouds, CAPE / CIN, helicities, reflectivity, ...) computed with wrf-python's methods, one CF-1.8
NetCDF and / or GRIB2 file per output time; a post.yaml / post.ini chooses fields, levels, units and packing.
[POST.md](POST.md).

## cppwrf-verify-obs: a run against surface observations

```bash
cppwrf-verify-obs run/wrfout_d01_* -o verify
cppwrf-verify-obs gpu/wrfout_d01_* --compare cpu/wrfout_d01_*
```

Downloads (and caches) the METARs (IEM) or ISD reports of the stations in the domain, or reads a CSV file; writes
bias, MAE, RMSE, correlation, wind and precipitation scores per lead time and station, plots and a summary.
[VERIFY_OBS.md](VERIFY_OBS.md).

## Reference factory for suite maintainers

From a CPPWRF source checkout, preview an option change with Python 3.11+.

```bash
python3 -m tools.reffactory --base P4 --set physics.bl_pbl_physics=2 \
  --set physics.sf_sfclay_physics=2 --builds cpu_dp,cpu_sp
python3 -m tools.reffactory --yaml tools/reffactory/examples.yaml --preview test_out/reffactory
```

The default prints the proposed suite files, the WRF 4.8.0 workflow command, the guarded finish command and the
targeted CPU CI command. Only an explicit `--preview` writes dry-run files. YAML batches need PyYAML.
P8 accepts `time_control.run_seconds: 600` for ten-minute straight runs. Explicit `compare` fields
require straight single-domain comparisons. Finish checks manifest coverage, NetCDF timestamps
and packed output digests before registration.
After reviewing the plan, `--go` dispatches the reference job. Once it succeeds, repeat the spec with
`--finish TAG --go` to publish data and install cases. Pending recovery blocks publication.
After reviewing the saved originals, use `python3 -m tools.reffactory.recover BACKUP_KEY --go`
to restore metadata. CI and GPU verification remain separate.
See [tools/reffactory](../tools/reffactory/README.md) for supported bases, release safeguards and proof requirements.
