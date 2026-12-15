# Week-long identity run (LR7)

CPPWRF CPU FP64 and FP32 are compared at tolerance 0 with WRF v4.8.0 real\*8 and default real\*4 over seven
simulated days. The suite cases are `tests/verify/cases/91_longweek.py` (slow cases). The WRF references are made on
GitHub-hosted runners by cppwrf-data's `wrfref` workflow. A single serial wrf.exe needs about 26 h for this week in
real\*8, but a job may run at most 345 min, so the reference is made in 12 h parts and spread over several jobs.

## Configuration

- Physics and grid: P4 (`configs/real_p4_r8.ini`), the same as the 24 h and 72 h long runs of
  `tests/verify/cases/65_long.py`. That is Kain-Fritsch, WSM6, YSU, the MM5 surface layer, Noah, RRTMG LW/SW with
  radt 1 and diff_opt 1 / km_opt 4, with dt 60 s on a 120 × 90 × 45 grid at 15 km.
- Period: 2026-10-12 00 UTC + 7 days. sst_update is 0.
- Output: history every 3 h (57 frames), wrfrst files every 12 h.
- Inputs: one GFS 0.25° forecast, 2026101200, f000 to f168 every 6 h (NOAA open data). They go through the WPS 4.6.0
  ungrib / metgrid that made the long runs' met_em files, then through real.exe of each WRF build. The met_em files
  of f000 to f072 must be byte-identical to the long runs' files.
- CPPWRF side: it runs the week and restarts at day 4 from its own wrfrst files. Every frame of both legs and the
  wrfrst files at day 4 are compared with WRF's. The CUDA cases `real_p4_r8_fp64_cuda_7d` and
  `real_p4_fp32_cuda_id_7d` (the latter derived) use the same references. On Colab they need
  `tools/colab/colab_run.sh --builds cuda_dp,cuda_sp_id --release-data --data-tag data-v3` (the FP64 and FP32 identity
  builds, and the tar from data-v3).

## Stages

`tools/longrun/dispatch.sh` prints each command. With `--run` it sends the command once and does not wait. Every
dispatch runs the `wrfref` workflow of cppwrf-data's branch `tools/LONGRUN` (`gh workflow run --ref`; `WF_REF`
overrides it), the gated revision described under "Publication" below. The preps refuse any other revision.

| Stage | What runs | Product |
|---|---|---|
| kit | `LR-wpskit.tar.gz` uploaded to the `wrfref` release | the WPS inputs (below) |
| A `lr7a` | `prep_stage_a.sh`: GFS download, WPS one time at a time, md5 check of f000–f072, real.exe r8 and r4 | `base_LRMET` (29 met_em), `base_LR7_r8`, `base_LR7_r4`, `base_LRKAGGLE` |
| B `lr7bN` | `prep_stage_b.sh` + `tools/gcp/wrf_ref_run.py ... run.segment=43200 run.parts=A-B` for r8 and r4 in parallel | each part's history file (with its overlap frame) and wrfrst files |
| E `lr7e1` | `prep_stage_c.sh` with UPTO=1 (`dispatch.sh e`): the stage C checks on parts 0–1 only | nothing published; the go / no-go for the rest of stage B |
| C `lr7c` | `prep_stage_c.sh`: `tools/longrun/assemble.py` on all parts | only if every check passes: `base_LR7R8`, `base_LR7R4`: one wrfout with the 57 frames, wrfrst every 12 h, inputs, namelist |
| stage (local) | `make_data_tar.py` + `stage_local_tars.sh` | `longrun7_data.tar` in data-v3 (`run_LR7_r8`, `run_LR7_r4`, `met_LR7`), scanned before any upload |

How the parts fit together:
- Each 12 h part is WRF resumed from the previous part's wrfrst files (`restart = .true.`).
- Each part runs one history interval (3 h) past its end.
- `assemble.py` requires that overlap frame to be byte-identical, in every variable, to the resumed part's frame at
  the same time.
- In stage C, real\*8's first 72 h (25 frames) must also equal the uninterrupted 72 h reference `run_P4_72h_r8`
  (long72_data.tar) frame by frame, with the same model fields. That covers the first five part boundaries.
- The early check (stage E) runs after parts 0 and 1, before the other twelve parts are dispatched: both precisions'
  first boundary (hour 12, overlap frame at hour 15), the wrfrst files at 12 h and 24 h, and real\*8's frames 0–27 h
  (10 frames) against `run_P4_72h_r8`. A restart that is not bit-reproducible in this configuration therefore shows
  after two dispatches instead of after the whole week.

The result is a restart-chained WRF reference whose part boundaries are checked. An overlap frame shows only the
history fields 3 h after a restart: a difference in restart-only state that reaches the history later, or a
field outside the history, is not seen there. Equality with WRF's uninterrupted run is shown only where an
uninterrupted run was compared: real\*8 for hours 0–72. For real\*4, nothing is compared until the Kaggle run below.

Publication (cppwrf-data `tools/LONGRUN`, `.github/workflows/wrfref.yml`, marked `# wrfref-gate: 2`):
- When the setup (preload build, data fetch) or the prep fails, the job runs no reference command, no restart or
  resumed generator, no refs tar and no rerun.
- The assets step uploads nothing unless the job finished and its setup, prep, every reference command, the restart
  and resumed references (each with WRF's success line and its files), the refs tar and any requested rerun
  (`rerun.log` ending in `exit 0`) succeeded. The logs stay in the `wrfref-logs` artifact either way.
- A failed upload stops the job. After all parts and `TAG-refs_md5.txt`, it uploads `TAG-refs_parts.txt` (each
  part's name, size and sha256) last. The preps and `kaggle_straight.sh` read a tag only through this inventory,
  checking each part's size and sha256. A dispatch whose upload stopped part-way has no inventory and is refused.

Accepted only with records.
- Every prep refuses to start after a failed workflow setup (`setup.out`), without the libmvec_intel.so preload,
  when the CPPWRF checkout is not the dispatched `SRC`, or when the workflow is not the gated revision. The commit is
  read from the checkout's `.git` files, because the container has no git.
- `wrf_ref_run.py` writes `longrun_manifest.json` only after every part of a job has exited with status 0 and printed
  WRF's success line. It holds the sha256 of wrf.exe, the LD_PRELOAD library, every input file (tables and
  myoutfields included), the namelist, the seed wrfrst files and every output, plus the tools' commit.
- Stage A gives each directory a `contents.json` (the sha256 of its files, subdirectories such as
  `base_LRKAGGLE/lib` included) and `base_LR7_FL` a `stage_a.json` (flavour, commit, kit, real.exe, wrf.exe,
  preload, met_em). Stage B starts only from stage A directories that match their `contents.json` and whose
  `stage_a.json` names this flavour, `SRC`, the wrf.exe this job runs and its preload (sha256). It resumes from PREV
  only through PREV's manifest (its parts end at A − 1, same commit, same inputs, the seed it wrote). `in_LR7_r8` and
  `in_LR7_r4` appear together, and only when every check passed, so a failed prep starts no reference.
- `assemble.py` checks:
  - the manifests against the week's schedule given independently (604800 s, 14 × 43200 s, history 10800 s, wrfrst
    43200 s), against `SRC` and against stage A's record (wrf.exe, commit, preload sha256);
  - the chain of seeds, and that parts 0–13 are all there, each exactly once;
  - each part's frames, XTIME and SIMULATION_START_DATE, the 57 merged frames, and the 14 wrfrst files (each its
    own time, the run's origin, the floating variables 8 or 4 bytes);
  - real\*8's first 72 h against `run_P4_72h_r8` (exactly the run's first 25 frames, in order);
  - real\*4's fields against real\*8's (names, dimensions, types).

  It writes nothing on a failure, never removes an existing directory (an existing OUT is refused), and gives its
  result a `contents.json`. Stage C publishes both precisions or neither.
- `make_data_tar.py` packs a directory only when its files match its `contents.json` exactly.

A failed dispatch therefore uploads nothing (the logs stay in the run's artifact), and a dispatch whose parts are
incomplete has no inventory, which the next stage refuses.

`wrf_ref_run.py` prints `run_LR7_FL PART k: S s simulated, W s wall` for each part and records the wall times in
the manifest (`part_wall_s`).

`tests/tools/test_longrun.py` (ctest `longrun_tools`) runs `run.parts`, `assemble.py`, `compare_straight.py`, the
stage B / C / E prep scripts as `dispatch.sh` fills them, `dispatch.sh budget`, `kaggle_straight.sh`'s bundle check,
`make_data_tar.py` and `stage_local_tars.sh`. It uses a stand-in wrf.exe, local "release assets" and a stand-in gh,
in a temporary checkout with its own `.git/HEAD`, so it also runs from a `git archive` copy (CI). Each check has a
mutant that fails it.

## WPS kit

`LR-wpskit.tar.gz` (sha256 `391b5a09725cb71a1e18cb93acd10af4d448c04a6b71149cfad1f44ea161a260`, owner 0/0):

| Member | Size | What |
|---|---|---|
| `wps/ungrib.exe`, `wps/metgrid.exe` | 944984, 932584 | WPS 4.6.0, gfortran 14.2, Debian 13, dynamically linked (libgfortran, libnetcdff, libpng, libgomp) |
| `wps/geo_em.d01.nc` | 5656372 | geogrid output of the P domain (lowres static data) |
| `wps/Vtable` | 9607 | `ungrib/Variable_Tables/Vtable.GFS` |
| `wps/metgrid/METGRID.TBL` | 43626 | `metgrid/METGRID.TBL.ARW` |
| `wps/namelist.wps` | 666 | the domain; `geog_data_path = './geog'` (unused by ungrib / metgrid) |
| `known_met_em.md5` | 884 | md5 of the 13 met_em files f000–f072 of the 24 h / 72 h long runs |

## Dispatch order

0. long72_data.tar must be in data-v3 (stages E and C read it).
1. `kit`, then `a`.
2. `b lr7b1 0 0 -`: part 0 alone. Its refs.out has `run_LR7_r8 PART 0: 54000 s simulated, W s wall` (and r4's).
3. `b lr7b2 1 1 lr7b1`: part 1 alone.
4. `e lr7e1 "lr7b1 lr7b2" 1`: the early check. Go on only when its prep.out ends with `EARLY CHECK OK`.
5. `dispatch.sh budget W [OVERHEAD_MIN]` with the larger of the two part 0 wall times (s) prints the remaining stage B
   dispatches (as many 15 h parts per job as fit 85 % of its 345 min after the setup; default 25 min), the stage C
   command and the week's runner-hours. Parts 0–13 simulate 207 h in all (13 overlaps of 3 h included).
6. `c lr7c "<all lr7b tags>"`.
7. Locally, with the release parts of `lr7a` and `lr7c` downloaded (`gh release download wrfref -p 'lr7a-refs.tar.part*' -p 'lr7c-refs.tar.part*'`), run
   `make_data_tar.py longrun7_data.tar base_LR7R8=run_LR7_r8 base_LR7R4=run_LR7_r4 base_LRMET=met_LR7 -- <parts>`.
   Then run `stage_local_tars.sh` through the gate: it repacks, scans, splits, uploads and verifies the parts' size
   and sha256, then updates the metadata under the lock.

`dispatch.sh` refuses:
- a tag that is not `lr7` followed by 1–12 of `[a-z0-9]`;
- a tag that the `wrfref` release already has assets of;
- a `SRC` that is not a full commit sha;
- part 0 with a PREV, or a later part without one;
- an early check `e` of K outside 0–12.

A failed dispatch is therefore repeated under a new tag, and the next PREV names that tag. Stage A's tag is
`STAGEA` (default `lr7a`): a failed stage A is repeated as e.g. `STAGEA=lr7a2`, and every later stage is then
dispatched with the same `STAGEA`.

## Fallback

`kaggle_straight.sh FLAVOR HOURS` runs one uninterrupted wrf.exe from the simulation start, up to the 12 h session
limit, on a Kaggle CPU kernel. It uses the Debian 13 libraries of stage A's `base_LRKAGGLE` through their own ld.so,
so that glibc's libm and libmvec are those of the references. It reads `lr7a` only through its completion inventory,
requires both directories (every file below them) to match their `contents.json`, and requires the bundle's wrf.exe
and libmvec_intel.so to be those of `stage_a.json`.

Its main use is the real\*4 run's first 48 h, for which no uninterrupted real\*4 reference exists (recommended
before the real\*4 week is cited). `compare_straight.py <its wrfout> base_LR7R4/wrfout_d01_2026-10-12_00:00:00
--frames 17` compares the result with the chained reference. A window starting later is not supported: it would
need a seed wrfrst, which is the restart under test.
