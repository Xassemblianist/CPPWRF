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
  `real_p4_fp32_cuda_id_7d` (the latter derived) use the same references.

## Stages

`tools/longrun/dispatch.sh` prints each command. With `--run` it sends the command once and does not wait.

| Stage | What runs | Product |
|---|---|---|
| kit | `LR-wpskit.tar.gz` uploaded to the `wrfref` release | the WPS inputs (below) |
| A `lr7a` | `prep_stage_a.sh`: GFS download, WPS one time at a time, md5 check of f000–f072, real.exe r8 and r4 | `base_LRMET` (29 met_em), `base_LR7_r8`, `base_LR7_r4`, `base_LRKAGGLE` |
| B `lr7bN` | `prep_stage_b.sh` + `tools/gcp/wrf_ref_run.py ... run.segment=43200 run.parts=A-B` for r8 and r4 in parallel | each part's history file (with its overlap frame) and wrfrst files |
| C `lr7c` | `prep_stage_c.sh`: `tools/longrun/assemble.py` on all parts | `base_LR7R8`, `base_LR7R4`: one wrfout with the 57 frames, wrfrst every 12 h, inputs, namelist |
| stage | cppwrf-data `stage.yml` | `longrun7_data.tar` in data-v3 (`run_LR7_r8`, `run_LR7_r4`, `met_LR7`) |

How the parts fit together:
- Each 12 h part is WRF resumed from the previous part's wrfrst files (`restart = .true.`).
- Each part runs one history interval (3 h) past its end.
- `assemble.py` requires that overlap frame to be byte-identical, in every variable, to the resumed part's frame at
  the same time. Together, the parts are then WRF's uninterrupted run.
- In stage C, real\*8's first 72 h must also equal the uninterrupted 72 h reference `run_P4_72h_r8`
  (long72_data.tar) frame by frame. That covers the first five part boundaries.

`tests/tools/test_longrun.py` (ctest `longrun_tools`) covers `run.parts`, `assemble.py` and the stage B / C prep
scripts as `dispatch.sh` fills them. It uses a stand-in wrf.exe and local "release assets".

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

1. `kit`, then `a`.
2. `b lr7b1 0 0 -`: part 0 alone, which measures the runner's speed.
3. Continue with `b lr7bN A B PREV`, where PREV is the tag that ran part A − 1. Use two parts per dispatch if part 0
   took under 2.4 h, otherwise one.
4. `c lr7c "<all lr7b tags>"`. This needs long72_data.tar in the data release.
5. `stage lr7c`.

A failed dispatch is repeated under a new tag, because a shorter repeat would leave the old tag's later parts in
place. The next PREV then names the new tag.

## Fallback

`kaggle_straight.sh FLAVOR HOURS` runs one uninterrupted wrf.exe (up to the 12 h session limit) on a Kaggle CPU
kernel. It uses the Debian 13 libraries of stage A's `base_LRKAGGLE` through their own ld.so, so that glibc's libm and
libmvec are those of the references. Uses:
- the real\*4 run's first 48 h, for which no uninterrupted real\*4 reference exists;
- the window around a part boundary whose overlap check failed.

`assemble.py OUT BASE base_LR7R4 --check <its wrfout>` compares the result with the chained reference.
