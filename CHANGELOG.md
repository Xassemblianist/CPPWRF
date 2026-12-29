# Changelog

All notable changes of CPPWRF. Versions follow [Semantic Versioning](https://semver.org/): a change of the results of
a verified configuration, of a configuration key or of an output file is a new major version. CPPWRF's native
restart files (`restart_<step>.nc`) are not a stable interface: they are bound to the commit that wrote them; a run
resumes across versions from WRF's wrfrst files.

## Unreleased

### Fixed
- A run resumed from WRF's wrfrst files with the MYJ or QNSE surface layer writes U10E = V10E = 0 until the surface
  layer's next call, as WRF 4.8.0 does (seen in WRF real\*4 runs resumed with bldt = 5 min). This takes back the entry on
  U10E / V10E of an earlier release below, which described WRF wrongly.
- A run resumed from a wrfrst file keeps the file's HAILNC with a microphysics without hail, and SNOWNC / GRAUPELNC with
  one without ice (a refusal before); integer fields above 2\*\*24 are read exactly. CPPWRF's own restart files
  (`restart_<step>.nc`, format 9) carry the same fields and integers on, also through a run with `output.format = native`;
  a format 9 file without the fields its origin implies is refused.
- A resumed run whose first step writes an auxhist22 / auxhist23 file writes the restart file's HAILNC, SNOWNC and
  GRAUPELNC there, not 0.
- The real step in real\*4 rounds REAL namelist values (DX, DY, base_temp, eta_levels, the nests' DT) once, as WRF does.
- A resumed run whose microphysics does not set SNOWNCV, GRAUPELNCV or HAILNCV (Kessler after an ice scheme) goes on
  with the restart file's values where WRF passes them on: RUC the snow and graupel, Pleim-Xiu and `prec_acc_dt` the snow,
  Noah-MP all three. Noah-MP with `opt_snf` = 4 needs `cppwrf.allow_unverified` then (not compared with WRF yet) and its
  files carry the mark `restart.opt_snf4`.
- A run without microphysics (`mp_physics` = 0) resumed from a wrfrst file with rain in it (RAINNC, I_RAINNC or RAINNCV
  not 0) is refused: WRF keeps that rain in its output, the land surface and `prec_acc_dt`; CPPWRF wrote 0 before.
- A real-data run reads the record of its start time from wrfinput files with several records (each nest too), as WRF
  does, and stops when no record has that time. Before, the first record was read whatever its time. A resumed run still
  needs the wrfinput file and takes the record of the simulation's start. A wrfinput file without `Times`, or whose dates
  are not 19 characters, stops the run, as wrf.exe's open does.
- A wrfbdy file may begin before the simulation start (refused before) by whole boundary intervals: the records are taken
  by their times. A start inside a record is refused, and so is a resume with a wrfbdy file whose records do not fit the
  restart file's DTBC.
- `sst_update` = 1 reads `wrflowinp_d<domain>` whatever the wrfinput file is called; before, an INI file whose
  `real.wrfinput` had another name got the wrflowinp name from it.
- `NUM_LAND_CAT` missing or invalid in a wrfinput file: 20 with MODIFIED_IGBP_MODIS_NOAH, else 24, as WRF does, in the
  input check, the physics and the output alike (an attribute that is not an integer counts as missing).
- `time_step_fract_den` <= 0 is refused by the translator and `cppwrf_real` with every other value too.
- `fdda.obs_grid_id` above 5 is refused in an INI file too: WRF's arrays end there.
- Observation nudging takes the observation file and the nest level of the namelist's `grid_id` (WRF's default 1 for a
  missing entry), not of the domain's number, with domain 1's own `parent_grid_ratio` where that level uses it.

### Added
- `input_inname` and `bdy_inname` with `<domain>`, also as absolute paths; `input_inname` with `<date>`, `<year>`, `<month>`,
  `<day>`, `<hour>` in a run that is not resumed. A nest's output takes its attributes from its own input file, whatever its
  name. A leading blank in an input file name is skipped, as in WRF (netCDF skips it).
- `cppwrf_real` writes the boundary file under `bdy_inname` (the wrfinput files keep their names). It stops, before it writes
  anything, when that name reaches an input, another output or an existing file that is not an earlier boundary file of its
  own, also through a link; only a plain `wrfbdy_d01` is replaced whatever it holds, as before.
- Kessler with the ACM2 PBL on real-data runs (refused before); WRF runs it with no ice in ACM2.

## 1.8.6 (2026-12-22)

Verification: the full CPU CI on GitLab of the release candidate <!-- fact:candidate -->8f84774d<!-- /fact --> (pipeline <!-- fact:cpu_ci_pipeline -->3231443557<!-- /fact -->): <!-- fact:suite_checks -->1,175<!-- /fact --> suite checks, <!-- fact:suite_wrf_checks -->1,173<!-- /fact --> of them against WRF at tolerance 0 and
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
compared); the cases not run rest on the 1.8.5 and earlier GPU proofs. Details: docs/RELEASE_NOTES.md, "1.8.6 verification".

### Added
- `adjust_output_times` (`[output] adjust_output_times`): the `Times` of the wrfout frames and the names of the wrfout /
  auxhist files at the last whole output interval since the run's (or the resumed run's) start, as WRF's
  `adjust_io_timestr`; the translator refused the option before.
- `Z`, `Z_AT_W` and `LOWLYR` in a history stream (iofields_filename) hold what WRF's do: the heights of the step's
  updated geopotential inside the specified zone (they were the step's start), `LOWLYR` 1 with Ferrier-Aligo, MYJ, QNSE
  and Betts-Miller-Janjic (it was 0).

### Changed
- Configurations in which WRF's result is undefined or CPPWRF would differ from it are refused with an error; each is
  listed in docs/STATUS.md. Among them: WRF restart files of time step 0 or with accumulated fields, aerosol numbers,
  effective radii, gravity-wave statistics or Pleim-Xiu inputs the resumed run would not take as WRF does; a nest's
  own value of a physics option WRF has once for the run; negative `time_step_sound`, negative `bldt` with the
  adaptive time step, `damp_opt = 3` with `zdamp` 0; WRF tilings whose result depends on the tiles; option values and
  history fields that no case runs or that the model does not compute; RRTMG longwave with fewer than four layers and
  `cldovrlp` 1 to 5 (WRF reads a McICA seed outside its array).
- `nwp_diagnostics = 1` with the adaptive time step stops without `cppwrf.allow_unverified` (no WRF reference); with the
  switch the maxima of the output interval are reset by WRF's resolved `max_time_step` (with `max_time_step` unset they were not reset).

### Fixed
- Table files (Noah, Noah-MP, RUC, urban, P3) are read with Fortran's number formats (`D` exponents, `r*c` repeats) and
  by position where WRF does; a value WRF would not read stops the run. WRF 4.8.0's own tables give the same values.
- Noah-MP's soil time step count is rounded as gfortran's `NINT` does; the cumulus schedule of the adaptive time step
  keeps `cudtacttime` on a skipped call; `isfflx = 0` is passed on with `diff_opt = 1`; real namelist values in the
  FP32 builds are rounded once from their decimal text; the TKE of a wrfinput file is not read (WRF reads it from
  restart files only).
- `Z` in a history stream on the outermost ring of the specified zone, and everywhere without microphysics: WRF's last
  assignment there with `diff_opt` 1 or 2 (compute_diff_metrics), which rounds otherwise than the mean of `Z_AT_W`.
- FP32: a run resumed from its wrfrst file with a real\*8 wrfinput was refused because the two files' fields were not
  compared in the build's precision.
- A nest whose wrfinput lacks a hydrometeor or number concentration starts from the parent's interpolated field, as
  WRF's `med_interp_domain` leaves it (it was 0).
- `HT_COARSE` of a restart file written after the first step of a run with a nest of a nest: the terrain before that
  step's feedback.
- Restart: `SST` of a resumed Pleim-Xiu run's files is the restart file's; the alarms of a wrfrst file whose
  `MAX_WRF_ALARMS` is not 55 are disregarded, as in WRF; CPPWRF's own restart file keeps the digital filter's `DFI_Q*`
  fields and is read only with the dimension names, order and lengths it was written with (format version 8).
- `P_LEV_MISSING` of the auxhist23 files follows `diags.p_lev_missing`; an ensemble refuses members whose auxhist22 /
  auxhist23 names lead to one file.
- Thompson (FP64): the sign of a rain-graupel or rain-snow collection rate of -0 is kept, as WRF's `SIGN` does.

### Tests and tools
- Seven WRF 4.8.0 real\*8 runs of the output, nest and restart rules above are suite cases at tolerance 0
  (tests/verify/cases/93_realbit186.py: ADJO, HGTP, HGTF, NOQC, HTC3, PXSS, ALMX; `realbit186_data.tar`), and four of
  dynamics and drag options (CS20 `c_s` 0.2, CK10 `c_k` 0.1, G2NH0 `gwd_if_nonhyd` false, G2DX1 `gwd_dx_factor` 1),
  each on the CPU and on CUDA.
- test_mcica_checkpoint compares alpha's lanes with the host's libmvec in the CUDA FP64 build too (it compared them with
  the scalar exp there, and exited 77 off glibc 2.41).
- test_option_tiers checks without a build that no suite case sets a value of data/option_tiers.txt it would stop on.
- tools/reffactory plans, runs and publishes WRF reference variants (docs/TOOLS.md).
- Six CUDA FP64 legs whose data was missing in the 1.8.5 GPU proof read `v05_conus6_data.tar` / `v05_mynn6_data.tar`.
- ctest output_state, test_io_timestr, test_thompson_sign, test_fortran_tables, test_cu_schedule, test_wrfrst_resume
  and test_moist_order; restart_alarm, restart_guard, nest_guard and ensemble extended.
- Documentation audit: the claims table lists the FP32 cases that back each option, refusal conditions are those of the
  code, numbers of earlier releases are labelled as such; the Zenodo DOI of 1.8.5 (10.5281/zenodo.25417131).

## 1.8.5 (2026-12-19)

Verification of cc5a6682, a documentation-only update to `83491c91` (the commit of the GPU runs; docs/RELEASE_NOTES.md, "1.8.5 verification"): the full CPU CI
passed (GitLab pipeline 3222184327: 1,164 suite checks, 1,162 against WRF at tolerance 0 and 2 CPPWRF
self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests, 111 / 114 ctest tests of the
CPU FP64 / FP32 builds); CUDA FP32 identity: 419/419 checks at tolerance 0 on a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115); CUDA FP64:
557 of 558 attempted legs passed (557/558) on a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115), 556 of them against WRF at tolerance 0 and 1 restart
self-consistency check (the 10 drop-in RRTMG legs and the 18 new shortwave arms among them). Of the 563 `cuda_dp` legs
that run RRTMG, five were omitted and `real_d0_r8_fp64_cuda_chain` failed because matching WRF reference frames were
unavailable; all six passed in 1.8.4. The legs that run no RRTMG run no code 1.8.5 changes and rest on the earlier
proofs. No sm_120 or A100 GPU ran in the 1.8.5 proof.

### Added
- RRTMG shortwave's GPU batch has two optional forms, both off by default (the default kernels are unchanged):
  `CPPWRF_SW_SFCDIR=1` keeps the direct-beam contributions at the surface only and forms the direct, UV and near-IR
  sums there (smaller work arrays); `CPPWRF_SW_REUSE=1` (without aerosols; the CUDA FP64 and FP32 identity builds)
  skips, in clear-sky layers within `reftra_sw`'s conditions, the delta scaling and the repeated direct-beam
  exponential whose results are known. Both up to 48 layers (above, the default forms). The CPU builds have no such
  forms. ctest test_sw_speed and test_sw_batch_speed compare every output of the forms with the default byte for
  byte; tests/verify/cases/87_sw_speed.py runs 18 `cuda_dp` and 16 `cuda_sp_id` arms against WRF at tolerance 0.

### Tests and tools
- The verification harness: `suite.require_vars=VAR,...` fails a case whose compared streams lack a listed variable;
  `suite.env_wrfrst` compares a switched run's wrfrst files with those of the same configuration run without its
  `suite.env` switches (for references that carry wrfout only). The 87_sw_speed arms require WRF's ten
  restart-only surface shortwave fields (`SWDDIR`, `SWDDIF`, `SWDDIRC`, `SWVISDIR`, `SWVISDIF`, `SWNIRDIR`,
  `SWNIRDIF`, `SWDDNI`, `SWDDNIC`, `DIFFUSE_FRAC`).
- `ctest -R '^tile_nest_stress$'` limits GPU concurrency using estimated memory requirements (and the host's memory,
  cgroup limits included) and fails if fewer than two runs fit in device memory, instead of running into
  out-of-memory errors (the 1.8.4 known issue). It passed on the L4 with the default cap. It also fails on a binary
  whose `--version` it cannot read, on fewer than 2 runs, on a run killed by a signal and on a run without its 2 x 2
  tiles, and clears `CPPWRF_TILES`, `CPPWRF_TILE_DEVICES` and
  `CPPWRF_TILE_CHECK` for its runs; mutation tests in `tests/verify/test_tile_nest_stress_mutations.py`.
- The drop-in cases `run_p4`, `run_met_p4` and `run_met_su1` read the new data tar `v05_p4su1_steps_data.tar`
  (release data-v3: the P4 and SU1 run directories only) instead of `v05_files_data.tar`, so a GPU runtime can run
  all 10 drop-in `cuda_dp` legs that run RRTMG.
- The Kaggle, Colab, AMD and benchmark tools find a data tar in the release data-v1, then in data-v3
  (`DATA_TAG`, `DATA_EXTRA_TAGS`; the first release that lists a tar wins), each part and `.links` file checked
  against its release's SHA256SUMS; ctest multi_release_fetch.
- The Zenodo DOI of 1.8.4 (10.5281/zenodo.25226350) in README, CITATION.cff and the release notes.

## 1.8.4 (2026-12-15)

Verification of the release candidate d1ec3dcc (docs/RELEASE_NOTES.md, "1.8.4 verification"): the full CPU CI
passed (GitLab pipeline 3196437918: 1,164 suite checks, 1,162 against WRF at tolerance 0 and 2 CPPWRF
self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests, 108 / 111 ctest tests of the
CPU FP64 / FP32 builds); CUDA FP32 identity: 403/403 checks at tolerance 0 on a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115); CUDA FP64:
535/535 legs on a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115), 534 of them against WRF at tolerance 0 and 1 restart self-consistency check (535 of
the 545 `cuda_dp` legs that run RRTMG; the 10 drop-in RRTMG legs did not run for 1.8.4; the legs that run no RRTMG run
no code 1.8.4 changes and rest on the earlier proofs). No sm_120 or A100 GPU ran in the 1.8.4 proof.

### Changed
- RRTMG longwave and shortwave McICA draw their subcolumns from generator checkpoints (`CPPWRF_MCICA_PAR`, default 1): each
  subcolumn starts from its exact generator state, computed in closed form from the column's permuted seed, so the
  draws are those of the serial loop (ctest test_mcica_checkpoint). The GPU batches run one thread per (column,
  subcolumn); the CPU column drivers loop over the subcolumns, each from its checkpoint. `CPPWRF_MCICA_PAR=0` selects
  the earlier serial form.
- `cldovrlp = 4` in the FP64 builds: the overlap parameter alpha is computed with WRF real\*8's two-lane libmvec exp
  on level pairs (the scalar exp in an odd last trip), as WRF does; before, the scalar exp, which differs in the last
  bit for some levels. No suite output changed (alpha only enters a comparison with a draw on the generator's
  2^32-point grid).

### Fixed
- RRTMG shortwave `reftra_sw`: each `min(.., 500)` returns WRF's operand on a NaN (the constant in the
  non-conservative branch, as gfortran's `minss`), on the host and the device; a NaN optical depth took an index
  outside the exponential table before. Physical inputs are unchanged (ctest test_reftra_nan).
- RRTMG shortwave `taumol`: with `laytrop = 0` (every layer above about 96 hPa) band 26's solar source stays 0, as in
  WRF's taumol26, which writes it only inside its lower-atmosphere layer loop. Not reachable in the verified
  configurations; ctest test_taumol_solfr checks all bands' solar-source layers against WRF's loops at the extremes
  of `laytrop`.

### Tests and tools
- ctest `verify_harness_mutations` runs the verification harness's mutation tests (`tests/verify/test_*_mutations.py`);
  their stubs take the signatures of `wrf_suite.run` and `dropin_run`.
- `tools/release_facts.py --pending` lists every placeholder, `release_date` included; a `release_date` that is
  neither a calendar date nor `[DATE PENDING]` is refused.
- test_mcica_checkpoint exits 77 (skipped) when its only differences are `cldovrlp = 4` alpha lanes against a host
  glibc other than 2.41 (glibc 2.39's two-lane exp differs in the last bit).

## 1.8.3 (2026-12-12)

Verification of the release candidate fd7c0678 (docs/RELEASE_NOTES.md, "1.8.3 verification"): the full CPU CI
passed (GitLab pipeline 3189163349: 1,164 suite checks, 1,162 against WRF at tolerance 0 and 2 CPPWRF
self-consistency checks, 44 output-file and 14 ideal-file checks, 58 differential tests, 104 / 107 ctest tests of the
CPU FP64 / FP32 builds); CUDA FP32 identity: 403/403 checks at tolerance 0 on a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115); CUDA FP64: the
32/32 legs added or changed in 1.8.3 on a Colab A100 (NVIDIA A100-SXM4-40GB, sm_80, nvcc 13.1.115): 30 against WRF at tolerance 0, 2
restart self-consistency checks; the CUDA FP64 build's device code is that of 1.8.2. The release numbers are kept in
`data/release_facts.toml` (see Added).

### Added
- CUDA cases and run-time switch arms for the GPU coverage gaps: the nested MYNN case N3M, P4 restarted in 2 x 2 tiles
  (chain), the drop-in RSM case, em_squall2d_y in 1 x 3 tiles, the layout-restart legs, P8's Grell-Freitas chain,
  eight option-restart twins (AER2, AER2S, AER3, NSTS, X4WET1, PX1M, FIS3, A09) and ADTK in CUDA FP64; swint_opt 1
  in 2 x 2 tiles in all four builds; run-time switch arms (`CPPWRF_DEVICE_MEMORY_MIB=512`, the RRTMG switches, the
  column-physics and launch forms) on P4 in CUDA FP64 and CUDA FP32 identity. The selftest checks every CPU FP64
  combination row against the CUDA FP64 combination rule.
- `CLA.md`: the contributor licence agreement, and its section in CONTRIBUTING.md; a pull request is checked by the
  workflow `.github/workflows/cla.yml` (a contributor signs by commenting on the pull request; the logic in
  `tools/ci/cla_check.js`, ctest `cla_check`).
- `data/release_facts.toml` and `tools/release_facts.py`: the release numbers that the README, STATUS, USER_GUIDE,
  the release notes and this changelog repeat, in one file; the documents carry them in marked spans, and ctest
  `docs_facts_current` fails when a span differs from the file. `--pending` lists the numbers not filled in yet.
- FP32 cases against WRF real\*4 for the last option values that had FP64 cases only (a value the cases do not
  show active stays unproven, below): SLAB0 (5-layer thermal diffusion LSM), KTOFD (`kim_tofd`), AER3 (`mp_physics = 28` with `aer_opt = 3`),
  each on P4 at 06 UTC from WRF real\*4's real.exe; U4L (`use_wudapt_lcz = 1`); X4GL (Noah-MP `opt_gla = 2` on an
  X4 input with glacier cells); OBN (observation nudging on N3, `obs_twindo = 0` on the nest); MV2 (`corral_dist`) and
  VX2 (`vortex_interval`, `max_vortex_speed`, `track_level = 70000`, `time_to_move`, `corral_dist`) against WRF
  real\*4 dmpar with moving nests. References `tests/verify/refs/fp32par3_refs.txt`, data `fp32par3_data.tar`.
  Five of the values stay unproven in FP32 (`python3 tools/verified_options.py --unproven`): the cases do not
  establish that their code acts: `ifsnow = 0` (SLAB0's reference has no snow cover), `aer_opt = 3`, `opt_gla = 2`
  (the glacier cells stay under snow below freezing), `vortex_interval` and `max_vortex_speed` (the moves are the
  same). AER3, X4GL and VX2 run those values with `cppwrf.allow_unverified`.

- FP32 cases against WRF real\*4 that reach option values the earlier cases ran without reaching their code (rule:
  verified = a suite case reaches the value's code and a mutant of the value fails it): W1C (R3 at dt 450 s:
  `w_damping = 1`, `w_crit_cfl`), ADSC / ADSH (`target_cfl`, `target_hcfl` below the run's CFL), OPDM
  (`extrap_below_grnd = 1`: `p_lev_missing`), TSA0 / TSA3 / TSA4 (Thompson's scalars with `scalar_adv_opt` 0 / 3 /
  4) and SN4CL (spectral nudging for 100 min: `dtramp_min > 0`). ADSM (`min_time_step = 45`) and N2S0
  (`smooth_option = 0` with two-way feedback) match WRF real\*4 too, but no mutant has failed them on their results:
  `min_time_step` and `smooth_option = 0` stay unproven, and ADS / ADSC / ADSH / ADSM (ADN3B's `min_time_step`),
  N2S0 and the fast build's N2 run with `cppwrf.allow_unverified`. References `tests/verify/refs/fp32par4_refs.txt`, data `fp32par4_data.tar`. Their 19
  `cuda_sp_id` twins passed on the GPU (1.8.3 verification).

### Changed
- The CUDA FP32 identity build runs RRTMG shortwave's g-point kernel with layer-chunk gathers and a 16 KB launch pad
  by default (`CPPWRF_SW_GATHER` 1, `CPPWRF_SW_GPOINT_PAD` 16; measured on the Colab G4 for 1.8.0: C4 time per step -4.6 %): the
  same bits (ctest test_sw_gather); setting both variables to 0 selects the earlier form. The other builds keep
  their forms (CUDA FP64 on the G4: +2.9 % on C4 with the gathers).
- `aer_opt = 3`: the FP32 build's own refusal in the radiation is removed; the option gate still refuses it (unproven).
- The FP32 builds' option table credits a value only where its code runs: `scalar_adv_opt` only with WRF scalars
  (number-concentration schemes, MYNN's advected QKE), `smooth_option` only with feedback, `p_lev_missing` only with
  `extrap_below_grnd = 1`, `kvdif` only where the vertical diffusion reads it (no PBL scheme; diff_opt 1 or km_opt 1;
  also in the model's check), and the data-dependent values only from the cases above. Back to unproven, so refused
  without `cppwrf.allow_unverified`: `opt_stc = 3` (no case's snow reaches it), `opt_runsub = 6, 7`,
  `bl_mynn_mixscalars = 1` and `iccg_method = 2` (no code of their own: never proven), and `kvdif`'s default where it
  acts. X4OB, X4OD, X4OE, MYO2 and LT1B run those values with `cppwrf.allow_unverified`. `smooth_option` without
  feedback is not checked (the smoother runs only in the feedback; also in the model's check).
- STATUS and USER_GUIDE no longer call FP64 values verified that the suite runs without reaching their code
  (`scalar_adv_opt = 4`, `w_crit_cfl`, the adaptive step's targets and `min_time_step`, `p_lev_missing`, the vortex
  search values, `bl_mynn_mixscalars = 1`, `ifsnow = 0`, `opt_runsub = 6, 7`, `iccg_method = 2`, four
  observation-nudging values).

### Fixed
- Adaptive time step: `cudt` is reset to 0 on every domain when domain 1's `cu_physics` is BMJ (2) or Tiedtke
  (6) (WRF's check_a_mundo tests `cu_physics(1)`; the translator also handles WRF's SAS values); it was reset by each domain's own scheme, so a nest without cumulus
  kept `cudt` (its wrfrst STEPCU and its files' CUDT differed from WRF's). Suite case ADTK.
- A run resumed from WRF's wrfrst files with the MYJ or QNSE surface layer starts with U10E / V10E = U10 / V10, as
  WRF's phy_init sets them (they were 0 until the surface layer ran). ctest restart_resume.
- `bl_mynn_edmf > 0` with `ishallow > 0` and the MYNN PBL is refused with WRF's check_a_mundo message (the model ran
  it from a native configuration; the translator refused it). ctest combo_guard.

## 1.8.2 (2026-12-11)

Verification of the release candidate `8196fa7f` (docs/RELEASE_NOTES.md, "1.8.2 verification"): the full CPU CI
passed (GitLab pipeline 3177591354: 1,127 suite checks, 58 differential tests, 100 / 103 ctest tests of the CPU FP64
/ FP32 builds), and the CUDA FP32 identity suite passed on a Colab L4 (sm_89: 354/354 at tolerance 0, with the 88
twins of the cases added in 1.8.2), and the CUDA FP64 suite's 697 checks are credited at tolerance 0 across a Colab G4 and a Colab T4
(the G4 run's own summary recorded 695 passed and 2 failed; credited: 686 checks on the G4, RTX PRO 6000 Blackwell,
sm_120, and 11 rerun on the T4, sm_75, after a data-staging error of the GPU runner; see the release notes). The
full CPU CI passed again at `1e91a5e5`, the last commit that changes code, tools or data (GitLab pipeline 3184323397:
the same 1,127 suite checks, 1,125 against WRF at tolerance 0 and 2 CPPWRF self-consistency checks, and 101 / 104
ctest tests with the claims table's case check below, ctest `claims_tool`); no commit after `8196fa7f` changes model
source, and later commits change docs only.

### Known limitation
- **Known limitation (rule: verified = active case + failing mutant).** A value counts as verified only when a suite
  case reaches the code the value selects and a mutant of the value makes that case fail. A review of the 1.8.2 option
  rows found values that suite cases set without reaching their code: the branch stays inactive in the cases' data, or
  the value takes the same code as another one (`opt_runsub` 6 and 7 that of 3, `iccg_method = 2` that of 0;
  `bl_mynn_mixscalars` has no physics reader, as in WRF). The CPU FP32 and CUDA FP32 identity builds (and the fast
  CUDA FP32 build, which accepts the identity build's rows) accept these 16 values without an active suite case:
  `w_damping = 1`; the adaptive time step's `target_cfl`, `min_time_step` and `target_hcfl`; `smooth_option = 0`;
  `scalar_adv_opt` 0, 3 and 4; `opt_stc = 3`; `opt_runsub` 6 and 7; `p_lev_missing`; `dtramp_min` above 0;
  `bl_mynn_mixscalars = 1`; `w_crit_cfl`; `iccg_method = 2`. In CPU FP64 and CUDA FP64 (which do not check option
  values against a table) the "verified" wording of these values has no active case: `scalar_adv_opt = 4`,
  `w_crit_cfl`, `min_time_step`, `target_cfl`, `target_hcfl`, `p_lev_missing`, `vortex_interval`, `max_vortex_speed`,
  `bl_mynn_mixscalars = 1`, `ifsnow = 0`, `opt_runsub` 6 and 7, `iccg_method = 2`, `obs_dpsmx`, `obs_sfcfact`,
  `obs_sfc_scheme_vert = 1` and `obs_nudgezmax` (`opt_gla = 2` in FP64 is still under review). In the next release
  each of them either gets an active suite case with a failing mutant or returns to unproven (in the FP32
  builds: refused without `allow_unverified`); this review changed no table, tool or code in 1.8.2.

### Added
- `cppwrf-check NAMELIST --suggest [--build B] [--write OUT]` (`python/cppwrf/suggest.py`): low-cost sets of
  namelist edits, found within a bounded search, after which the namelist passes the build's verification checks
  without `allow_unverified` (`data/verified_combos.txt`, and for FP32 builds `data/verified_options.txt`), ranked by
  cost (physics schemes before features before secondary options), each with the suite cases that cover it (different
  cases may cover different parts of a suggestion; a default is accepted without a case where the FP32 builds'
  [option-value rule](docs/USER_GUIDE.md#option-values-of-the-fp32-builds) accepts it); WRF's rules between domains kept, unported values replaced by ported ones, every
  candidate translated and checked again; `--write` keeps the namelist's layout and marks each edited line. ctest
  `suggest_tool` (`tests/tools/test_suggest.py`): 13 WRF namelists (`tests/tools/suggest_namelists`: WRF 4.8.0
  test/em_real ones, tutorial and forum-style ones), every suggestion checked by the Python check and, when `CPPWRF_BIN` is set (CMake sets it when the `cppwrf` target exists), the model's `--check-combination`,
  with selector, option and tool mutants.
- N3E5: the three-domain nest N3T20 with epssm 0.1 / 0.1 / 0.5 (d03's acoustic off-centring away from its default)
  against WRF real\*4 (CPU FP32) and real\*8 (CPU FP64), 3 steps and 1 h, every domain at tolerance 0; CUDA FP32
  identity and CUDA FP64 twins passed on a GPU (`tests/verify/cases/61_nest3.py`, references `tests/verify/refs/epssm32_refs.txt`, data
  epssm32_data.tar in the second tar release data-v3). The FP32 builds accept epssm away from 0.1 (`dyn.epssm *` rows
  of `data/verified_options.txt`); before, they refused it.
- FP32 parity, part 1: eight CPU FP32 cases (each with its CUDA FP32 identity twin) against WRF v4.8.0 real\*4 at
  tolerance 0, for option values that before only FP64 cases set (`tests/verify/cases/89_fp32_parity.py`, references
  `tests/verify/refs/fp32par1_refs.txt` with `fp32par1_prep.sh`, data fp32par1_data.tar in data-v3):
  `ideal_quarter_ss_fp32_cpu{,_2h}` (em_quarter_ss initialised as WRF real\*4's ideal.exe does: Kessler, diff_opt 1 /
  km_opt 1 with khdif / kvdif, mix_full_fields, hybrid_opt 0, periodic); OPC on P4 (damp_opt 0, moist / scalar_adv_opt
  3, hypsometric_opt 1, o3input 0, ghg_input 0, use_mp_re 0, isftcflx 2, iz0tlnd 2, kfeta_trigger 3, topo_wind 2,
  shadlen, output_diagnostics 1), OPD (damp_opt 1, moist / scalar_adv_opt 0, h_adv_order 6, v_adv_order 4, cldovrlp
  0, p_lev_diags with use_tot_or_hyd_p 1, extrap_below_grnd 2, p_lev_missing) and OPE (moist / scalar_adv_opt 4,
  icloud 0, isfflx 0). The FP32 builds accept these 33 values; the individual values on the FP32 `--unproven` list
  went from 164 to 131 in CPU FP32 and CUDA FP32 identity, and from 154 to 125 in the fast CUDA FP32 build.
- The idealized initialisation (`src/cases/wrf_ideal.cpp`) has an FP32 path that computes as WRF real\*4's ideal.exe
  does (REAL constants, the vectorised exp of the eta levels, powf in the sounding, the base state in REAL); the FP64
  path is unchanged (its object file is byte-identical).
- FP32 parity, part 2: 35 more CPU FP32 cases, 70 with their comparisons at other lengths (each with its CUDA FP32
  identity twin), against WRF v4.8.0 real\*4 at tolerance 0
  (`tests/verify/cases/89_fp32_parity.py`, references `tests/verify/refs/fp32par2_refs.txt` with `fp32par2_prep.sh`, data fp32par2_data.tar in data-v3): em_quarter_ss
  with TKE diffusion and tke_adv_opt 0 (QK2), em_squall2d_x / _y, em_grav2d_x and em_hill2d_x from WRF real\*4's
  ideal.exe; on P4 momentum_adv_opt 3, top_lid, topo_wind 1, bmj_rad_feedback, opt_thcnd 2 (OPF), diff_opt 2 / km_opt
  2 with tke_adv_opt 2 / 4, moist / scalar_adv_opt 2, mix_isotropic, the mix2 / mix6 switches and Grell-Freitas-Li's
  clos_choice 1 / 4 / 7 / 10 (OPG, OPH, OPI, OPJ), swrad_scat (OPI), QNSE with mfshconv 1 (OPJ), RUC with 6 levels
  (RUC6), the Pleim-Xiu LSM with 2 levels and pxlsm_modis_veg 1 (PXR, PXM), WDM6's ccn_conc (P4D6C) and lightning_option
  1 (LT1; LT1B with iccg_method 2, the IC:CG prescribed ratio, flashrate_factor, lightning_dt and
  lightning_start_seconds), 2 (LT2), 3 (LT3, on P6) and 11 with Grell-3D's cugd_avedx 3 (G3L), each on one domain in
  one patch with a fixed time step, not resumed; Noah-MP dveg 1, 3, 6-9, opt_btr 3, opt_rad 2, opt_rsf 3 / 4,
  opt_runsrf / opt_runsub 2 / 6 / 7, opt_scf 2, opt_snf 3 / 5, opt_tksno 2-5, opt_compact 1, opt_wetland 1 and
  soiltstep 180 (X4OC-X4OH); MYNN's cloudpdf -1
  / -2 and surface-flux options (MYO3, MYO4); the ocean mixed layer's and PWP's options (OML2, PWP2); lakedepth_default
  (LK2); the observation-nudging options of OB2-OB4 (OBX, OBY, OBZ); grid nudging with fgdt / fgdtzero and a ramp
  before gfdda_end_h (FDX, FDY, drop-in). The FP32 builds accept these values (with the active-case changes under Fixed below: 312 value rows per FP32
  identity build, 181 in 1.8.1 and 213 after N3E5 and part 1; 16 accepted values have no active case yet, see the
  known limitation above); the individual values on the FP32 `--unproven` list went from 131 after part 1 (164 in
  1.8.1) to 11 in CPU FP32 and CUDA FP32 identity, and from 125 (154) to 11 in the fast CUDA FP32 build (`--unproven` lists 11 paired values separately; left: the moving nests' corral and vortex-following options, obs_twindo 0, aer_opt 3 (FP64 only: refused in FP32 even with allow_unverified),
  ifsnow 0, kim_tofd, opt_gla 2, use_wudapt_lcz).
- CPU FP32 and CUDA FP32 identity: damp_opt 2 (rk_rayleigh_damp) computes the sin of its vectorised k loops as WRF real\*4 does (libmvec's
  4-lane sinf for iterations 0 ... 4*(n/4)-1, the scalar sinf for the rest); the FP64 object is byte-identical.
  PWP2's real\*4 reference is WRF real\*4's real.exe and wrf.exe with 20 ocean levels (run_PWP2L_r4,
  fp32par2pwp_data.tar in data-v3).
- FP32: the Pleim-Xiu LSM's fractional snow cover (PXSNOW) uses EXP(-SALP) as WRF real\*4 folds it (SALP = 2.6
  rounded to REAL first: 0x3d981cc0, not exp(-2.6) rounded to float); SNOWC moved by up to 4 ulp on about 2% of the
  inputs. Unit test test_px_snow checks PXSNOW bit for bit against WRF's subroutine compiled by gfortran 14.2 (real\*4
  and real\*8) on 72000 snow / SNUP inputs; the real cases' snow (P4) has no point close enough to a rounding tie to
  show it.
- `tools/gcp/wrf_ref_run.py`: `run.wrf=PATH` runs another wrf.exe than the flavour's (the 2-D idealized references:
  WRF builds them only without nesting).
- `tests/verify/wrf_suite.py`: `suite.ignore_atts=ATT,...` in a case's --set list leaves those global attributes out
  of the comparison with WRF's history (attributes of the reference's WRF build, as the QSS cases' NTASKS_X /
  NTASKS_Y: WRF real\*4's dmpar build writes 1, CPPWRF's ideal history the serial ideal build's -1).

### Changed
- The FP32 builds' option rule has new `paired` / `pair` rows (`data/verified_options.txt`), so unverified FP32 pairings
  stop at start-up (for example a resumed lightning run, which the new FP32 lightning cases do not cover); the rule, with what
  `cppwrf.allow_unverified` overrides: [Option values of the FP32 builds](docs/USER_GUIDE.md#option-values-of-the-fp32-builds). A `cppwrf_ndown` run whose unverified values
  `&cppwrf allow_unverified` lets run marks `wrfinput_d02` and `wrfbdy_d02` (`CPPWRF_UNVERIFIED_OPTIONS`, `ndown:<option>=<value>:unverified`).
- `cppwrf-check --suggest` offers only runs the model accepts without `&cppwrf allow_unverified` (the switch is
  ignored; a `--decomposed` run's refusals and the FP32 `pair` rows count); the fast CUDA FP32 build's wording says
  it accepts the identity build's rows too and its comparison tolerance is relative L2.
- The FP32 builds run the Pleim-Xiu LSM (`sf_surface_physics = 7`) and `lightning_option` (not resumed); before, they refused them
  as FP64 only. Their own real-data cases (FP32 parity 2: PXR, PXM, LT1, LT1B, LT2, LT3, G3L; not the idealized
  cases) compare them at tolerance 0 against WRF real\*4 in CPU FP32 and CUDA FP32 identity: Pleim-Xiu cold-started
  on one real-data domain from WRF real\*4's real.exe with its surface layer and ACM2 on two soil levels and no soil
  nudging; lightning on one domain in one patch with a fixed time step, not resumed, options 1 and 2 with
  microphysics and `do_radar_ref = 1` as WRF requires (their cases run WSM6), 3 with Thompson (LT3), 11 with the
  Grell-3D cumulus (the only one CPPWRF ports for it). The fast CUDA FP32 build accepts them through the identity
  build's rows and has no case of its own with them. The FP64 objects
  are unchanged (byte-identical).
- `examples/selftest/run.sh`: the FP32 self-tests no longer add `&cppwrf allow_unverified = .true.`; their
  em_quarter_ss namelist is within the FP32 builds' verified configurations.
- `tools/claims.py --check` (ctest `docs_claims_current`) also requires, for each case a claim row of `data/claims.tsv`
  names, a suite leg of that case with the claim's options in every build the row lists; rows that named FP64-only
  cases next to FP32 builds were split (VX2, MYNNSF1 / MYNNSF2, ADN3B / ADN3R). Unit test `tests/tools/test_claims.py`
  (ctest `claims_tool`).
- `tools/colab/stage_data.py`: an ideal case's sounding is the one its --set list names (else its configuration's),
  and its reference files may lie under `${CPPWRF_WRF_RUNS}` too (the wrfref workflow's ideal runs, as run_QSS_r4).
- Verified combinations, rule 4 (`src/io/verified_combos.cpp`, `tools/verified_combos.py`, `data/verified_combos.txt`
  header): a domain with BEP or BEP+BEM (`sf_urban_physics` 2, 3) needs its (urban, PBL) pair to have run in the build
  with each feature of the run. Before, BEP with BouLac resumed from a restart file was accepted because BEP and BouLac
  had each been resumed; it is now refused unless `allow_unverified` is set (then a warning and a mark in the output
  files' attributes; ctest `combo_cases`). All suite runs stay verified.
- BEP and BEP+BEM refuse a class-2 urban point when URBPARM.TBL's class 2 street directions, street widths, building
  widths or building height bins and their percentages differ from WRF 4.8.0's `run/URBPARM.TBL` (they set BEP's loop lengths; the cases run
  that table only; ctest `combo_guard`).
- cppwrf_ndown: the values outside its verified configuration (now also both domains' physics selectors, lake,
  urban, `fractional_seaice`, `spec_bdy_width`, `blend_width`) are unverified: refused unless namelist.input has
  `&cppwrf allow_unverified = .true.`, which runs with one warning per value. Refused in every case: `io_form_history`,
  `io_form_input`, `io_form_boundary` or `io_form_auxinput2` other than 2 and `time_step_fract_den` <= 0 (ctest
  `ndown_guard`).
- Verified combinations, rule 5 (`src/io/verified_combos.cpp`, `tools/verified_combos.py`, `data/verified_combos.txt`
  header): a nested run decomposed into tiles or MPI ranks is verified only in the layout of the decomposed nest cases
  (N3, OMLN3, TN3: two domains, `feedback = 1`, `smooth_option = 2`); a one-way nest, another smoother or a third
  domain decomposed is refused unless `allow_unverified` is set (then a warning and a mark in the output files'
  attributes; before: verified when each domain was). All suite runs stay verified (ctest
  `combo_cases`).
- Refused, by the model and the translator, as WRF stops on them or as no case runs them: spectral nudging
  (`grid_fdda = 2`) with nests; in spectral nudging a `dk_zfac_*` below 1 where a ramp uses it and `ktrop` above the
  model top, and negative `guv_sfc` / `gt_sfc` / `gq_sfc` in surface grid nudging (`grid_sfdda = 1`; WRF's messages, ctest
  `fdda_guard`);
  `icloud_bl` > 1 with a PBL other than MYNN (WRF's radiation driver then takes CLDFRA_BL: not ported); PWP
  (`sf_ocean_physics = 2`) with `fractional_seaice = 1`, as the 1-D ocean mixed layer already was; `sf_ocean_physics` without its column
  physics (ctest `combo_guard`).
- Unverified (refused unless `allow_unverified`, then a warning and a mark in the output files' attributes): a
  fixed-step run resumed from a WRF-format wrfrst whose Times is not ITIMESTEP x dt after the start
  (`restart_clock=itimestep_x_dt:unverified`; allowed, CPPWRF resumes at ITIMESTEP x dt, WRF at the file's
  whole-second Times), and `override_restart_timers = .true.` / `write_hist_at_0h_rst = .true.` in a resumed run
  (allowed, CPPWRF keeps the restart file's alarms and writes no history frame at the restart time, unlike WRF), in the model and in the drop-in translator
  (ctests `restart_resume`, `dropin_tools`).
- RUC runs mark `ruc_thin_snow_ilnb:wrf_undefined` in `CPPWRF_UNVERIFIED_OPTIONS` (the thin-snow layer index WRF
  leaves undefined; see the User Guide); `tests/verify/wrf_suite.py`: `suite.expect_mark` checks a case's marks.

### Fixed
- FP32 verified options: a value away from its default now counts only from a case that meets the known conditions
  under which its code runs (`tools/verified_options.py`: the acts conditions apply to the value rows too, and they may combine several
  controllers: `acts <key> <c1>=<d1>&<c2>=<d2> <v1>&<v2>`, read by `src/io/verified_options.cpp`). The conditions are
  now exact for the observation-nudging coefficients (the variable nudged), the surface observations' options (some
  variable nudged in the PBL), the vertical influence heights (obs_sfc_scheme_vert 0), obs_dtramp (obs_idynin 1),
  obs_scl_neg_qv_innov, dtramp_min (if_ramping 1), the lightning options and the scalars' mix switches (a scheme with
  WRF scalars). opt_gla 2 (no glacier cells in any FP32 case) is unproven again in the FP32 builds, as are the
  default obs_coef_temp / mois / pstr where the variable is nudged, obs_dtramp's default with obs_idynin 1 and
  dtramp_min's default with if_ramping 1. New FP32 cases against WRF real\*4 make scalar_mix2_off / scalar_mix6_off
  (OPK, OPL: WDM6), obs_sfc_scheme_vert 1, obs_sfcfact, obs_dpsmx (OBW: OBX with the PBL nudged) and obs_nudgezmax
  (OBV: 500 m, below the PBL tops) active.
- damp_opt 1 in CPU FP32 and CUDA FP32 identity: cal_dampkm's cos now takes WRF real\*4's vectorised `_ZGVbN4v_cosf` in the first
  4\*(n/4) iterations of its i loops and the scalar cosf in the rest (it took the scalar cosf everywhere, which differs
  in the last bit for about 5% of the arguments); the fast CUDA FP32 build keeps the scalar device cosf; FP64 is unchanged (its object file is byte-identical).
- `tests/verify/wrf_suite.py`: a WRF reference frame is found by XTIME within the rounding of WRF real\*4's REAL
  minutes (0.6 min is 36.0000014 s), so a case that ends at a time that is not a whole number of REAL minutes finds
  its last frame.
- Per-domain `auxhist22_interval` / `auxhist23_interval` (WRF's test/em_real `namelist.input.diags`): the translator
  wrote `[d0N] output.auxhistN_interval`, a key the model's configuration reader refuses, so such a namelist did not
  run; it now writes `[d0N] auxhistN_interval`, which the nest driver maps to the domain's output interval (ctest
  `nest_guard` plev_d02_interval: d02 every minute, d01 every 3 minutes).
- The translator refused `hrrr_cycling = .false.` with `restart = .true.` for `skebs`, `sppt` and `rand_perturb` but
  not for `stoch_force_opt = 1` (WRF's alias of `skebs`); it is now refused the same way.
- `&stoch` SPP (FP32 builds): a cold start reads SPFORCC2..4 / SPFORCS2..4 from wrfinput as WRF's input stream does
  (before: not read), and a restart reads all three SPP patterns' coefficients from wrfrst whenever SPP is on
  (ctest `stoch_input`: an edited wrfinput's coefficients reach the first frame and change step 1; no WRF reference
  run of an edited wrfinput).
- cppwrf_ndown: the `DT` attribute of `wrfinput_d02` / `wrfbdy_d02` includes `time_step_fract_num /
  time_step_fract_den`, as WRF's set_timekeeping computes it (before: the whole seconds only); an `iofields_filename`
  is read as WRF's modify_io_masks reads it, and one that changes domain 1's `h:0` or the nest's `i:0` / `i:2` is
  refused (before: not read).
- CI: `tools/gcp/suite_status.sh` judges `diff.log` and `ctest.log` in a targeted run (`--cases`, or a CI that passes
  its expected case list) whenever the run wrote them; before, it judged them only in the full suite, so a branch CI
  with failing differential or ctest tests could pass (`tests/verify/test_harness_mutations.py`). A run that keeps
  only some of its `--diff-jobs` parts now fails on the parts it did not run.
- Documentation: README's results table gives the v1.8.2 results (it gave v1.8.0's), no longer says an option's
  default is always accepted or that every FP32 build's option rows come from real\*4 cases; it now links the FP32
  option-value rule, which the User Guide states once ([Option values of the FP32 builds](docs/USER_GUIDE.md#option-values-of-the-fp32-builds)).
- FP32: the REAL namelist values (105 keys: lightning_start_seconds, radt, khdif, the nudging coefficients, ...) are
  rounded once from the decimal to float, as gfortran's READ into a real\*4, through `Config::get_wrf_real` (and
  `get_wrf_real_list`), instead of to double and then to float: a decimal next to a midpoint of two floats gave the
  neighbouring float (60.000001907348633 s: 60.0 instead of WRF real\*4's 60.000004, lightning one step early). The
  FP64 objects of the readers are byte-identical. Unit test test_config_real.
- Moving nests with a per-domain `restart_interval` (`[d01]` / `[d0N]`): the moving-nest restart checks read domain 1's
  interval, not the root key, so these checks are no longer skipped: vortex following with restart files within the
  run is refused, and prescribed moves with them are refused unless `allow_unverified` is set (then a warning and a
  mark in the output files' attributes) (ctest `nest_guard`).
- Observation nudging takes its vertical diffusion switch from the model's `diff_opt` (1 when khdif / kvdif are set
  without `dyn.diff_opt`), as WRF; before, an unset `dyn.diff_opt` was read as 0 (ctest `obs_diff_opt`).
- MYNN with `icloud_bl` 2, 3, ...: the boundary-layer clouds reach the radiation as with `icloud_bl = 1`, as WRF's
  radiation driver tests `icloud_bl > 0`; before, only 1 did (ctest `combo_guard` mynn_icloud_bl2_is_1).
- Nested resumed runs check each domain's restart file by content (a CPPWRF restart file renamed `wrfrst_d0N_*` is
  refused with a clear message; ctest `nest_guard`).

### Performance
- Acoustic small steps (`src/dyn/small_step.cpp`), less work (the old and new forms wrote byte-identical output in
  the timed runs below; separately, the suite's WRF comparisons in CPU FP64, CPU FP32, CUDA FP64 and CUDA FP32 identity pass at tolerance 0 with the new forms): no calc_p_rho after the last substep of an RK stage
  (nothing reads its al, p and pm1 before they are written again: calc_p_rho_phi writes al and p, and the undamped
  calc_p_rho at the start of the next RK stage writes pm1 before a damped call reads it; the last substep's halo fill leaves out p and al; kept when a `CPPWRF_VM_DUMP` dump runs); calc_p_rho loads all its inputs
  before its first store; small_step_prep computes advance_uv's map-factor ratios, advance_w's 1/msfty and
  c2a\*rdnw/(c1h\*mut+c2h) once per stage (the same operations on the same operands, recomputed every stage so moving
  nests stay correct). The skip is on by default in every build; the last three only in the builds that round every
  operation on its own (CPU, CUDA FP64, CUDA FP32 identity; also the HIP builds, which compile but have not run on an
  AMD GPU), not in the fast CUDA FP32 build. Each has a switch (`CPPWRF_SS_SKIP_LAST_PRHO`,
  `CPPWRF_SS_PRHO_LOADFIRST`, `CPPWRF_SS_MSF_RATIO`, `CPPWRF_SS_COEF_RATIO`; `=0` turns it off, all on by default);
  `test_dyn_gather` compares each, and all four, against none. On an RTX PRO 6000 Blackwell (sm_120, nvcc 13.1.115,
  Modal), steady d01 time per step (after step 10, median of 5 runs per form, all switches off against the
  defaults): CUDA FP32 identity M15 -5.5 %, L15 -5.2 %, P4 -0.6 %, C4 (N3 nest, 1 h) -1.0 %; CUDA FP64 M15 -3.1 %,
  L15 -3.5 %, P4 -0.9 %, C4 -1.4 %. The output files of both forms were byte-identical (M15, L15, P4, C4, 5 runs
  each, both builds).
- Kain-Fritsch (`src/phys/cu_kf/kf.hpp`), fewer loads and stores (the old and new forms wrote byte-identical output
  in the timed runs below; separately, the suite's WRF comparisons in CPU FP64, CPU FP32, CUDA FP64 and CUDA FP32 identity pass at tolerance 0 with the new forms): the closure's omega and
  sub-step sweeps keep the fluxes in registers and work in chunks of levels with all loads first; thetee and p00/p0
  are computed once per column and the adjusted ABE loop computes its terms ahead of the recurrence; the column
  setup is one chunked sweep. `CPPWRF_KF_SWEEP` = 0 / 1 / 3 / 7 selects a form (0 the previous code); the default is
  7 in the CPU builds, CUDA FP64 and CUDA FP32 identity, for every scheduled Kain-Fritsch call (`cu_physics = 1`); the fast CUDA FP32
  and the HIP builds have only the original form. `test_kf_sweep` compares
  forms 1, 3 and 7 with 0 byte for byte. On an RTX PRO 6000 Blackwell (sm_120, nvcc 13.1.115, Modal): the KF kernel
  takes 13-27 % less time (`CPPWRF_KTIME`, its side-stream overlap off, sum over 10 steps of P4 and M15: CUDA FP32
  identity -27 % / -25 %, CUDA FP64 -15 % / -13 %); with the overlap on (the default) the steady d01 time per step
  (after step 10, median of 5 runs per form, form 0 against 7) changed by 0 to -1.7 % (CUDA FP32 identity P4 -1.6 %,
  C4 -1.7 %; CUDA FP64 C4 -1.0 %, P4 0.0 %), and M15 / L15 showed no measurable change (the ranges of the runs
  overlap). The output files of both forms were byte-identical (M15, L15, P4, C4, 5 runs each, both builds).

## 1.8.1 (2026-12-07)

### Changed
- The FP32 builds (CPU FP32, CUDA FP32 identity, fast CUDA FP32) check the option values of a run against the values
  of the build's suite cases (compared with WRF real\*4 in CPU FP32 and CUDA FP32 identity; the deprecated fast CUDA
  FP32 build's rows come from its relative-L2 tolerance cases, and it also accepts the identity build's), and refuse
  the others. Until now an FP32 build accepted every option value that the FP64 builds are
  verified for, unless a specific refusal named it; three such values differed from WRF real\*4 without a message
  (sst_skin, tmn_update and WSM6's radar reflectivity, fixed in 1.8.0 with FP32 cases). `data/verified_options.txt`,
  generated by `tools/verified_options.py` from the suite cases and the model's sources, lists every option besides
  the ten physics selectors of the verified combinations (the keys of `[phys]`, `[dyn]`, `[fdda]`, `[stoch]`,
  `[diags]`, `run.case`, `tracers.names`, a nest's feedback, smooth_option, spec_bdy_width and blend_width, the
  moving nests' track_level, corral_dist, vortex_interval, max_vortex_speed and time_to_move, the adaptive time
  step's limits, adaptation_domain, step_to_output_time and time_step_sound) with its default, and per FP32 build the values its suite runs have: 356 options,
  414 value rows, 133 nodefault rows and 98 acts rows. Other keys (`time.dt`, the run length, output, paths, lists
  and the 10 free keys of the sections such as table_dir) are not in the table. A run of an FP32 build stops at
  start-up when a domain sets a listed option to a value that is neither its default nor a row of the build (integer
  and logical options value by value; real-valued options and integer magnitudes as a whole, away from their default;
  fdda dtramp_min above and below zero separately), naming each option, its value and what the build's cases run. A
  default that no case of the build runs where the option acts is refused too, set or not, where it acts (damp_opt 0;
  km_opt 1, constant K, with diffusion; mfshconv 1 with QNSE, the EDKF shallow convection (damp_opt 0 and mfshconv 1
  in CPU FP32 and CUDA FP32 identity: fast CUDA FP32 cases run them); radt 0 with radiation or topo_shading;
  observation nudging's obs_ionf and nudging switches at their defaults; the acts rows say where each such option
  acts); options that the run's other options switch off are not looked at (km_opt 0 / 1 / 4 and kvdif without
  diffusion, khdif without constant K; km_opt 2 / 3 / 5 are checked also with diff_opt 0); num_soil_layers is checked
  as the number of layers the model runs (RUC without 9 runs 6); WRF's aliases count as the options they stand for
  (stoch_force_opt, stoch_vertstruc_opt; prec_acc_opt as prec_acc_dt implies it). `cppwrf --check-combination`,
  `wrf2cppwrf.py` and `cppwrf-check` check the configuration (and each ensemble member's); the values the model takes
  from wrfinput or namelist.input (hybrid_opt, hypsometric_opt, convtrans_avglen_m) are checked by the model when it
  reads them, as if set (hypsometric_opt also when the configuration sets 2 and the input's missing attribute makes
  it 1). `cppwrf.allow_unverified = true` (the run's own configuration's, for every domain of a nested run) runs it
  with a warning and `option=<build>:<key>=<value>:unverified` in the `CPPWRF_UNVERIFIED_OPTIONS` of every wrfout /
  wrfrst file. Newly refused in an FP32 build without the switch: the option values that FP64 cases run and no case of
  the build does (`tools/verified_options.py --unproven`: 164 for CPU FP32 and CUDA FP32 identity, 154 for the fast
  CUDA FP32 build, which also accepts the identity build's rows), among them constant K diffusion (km_opt 1 with khdif / kvdif), damp_opt
  0 / 1 / 2, a nudging ramp before end_h (dtramp_min < 0), the moving nests' corral and vortex options other than
  the defaults, passive tracers, the advection options
  0 / 3 / 4 and momentum_adv_opt 3, h_adv_order 6 and v_adv_order 4, hypsometric_opt 1, topo_wind, the Noah-MP
  values dveg 1 / 3 / 6-9, opt_runsrf / opt_runsub 2 / 6 / 7, opt_rad 2, opt_rsf 3 / 4, opt_snf 3 / 5, opt_tksno 2-5
  and opt_wetland 1, MYNN's bl_mynn_cloudpdf -1 / -2, isftcflx 2, iz0tlnd 2, cldovrlp 0, icloud 0, kfeta_trigger 3,
  the Grell closures (clos_choice), num_soil_layers 2 / 6, output_diagnostics, the lightning and ocean options, the
  observation nudging variants, hybrid_opt 0 and the idealised cases. The FP64 builds do not apply this rule.
  (USER_GUIDE.md, "Option values of the FP32 builds".)

### Added
- FP32 identity for option values that FP64 cases run and that the rule above would refuse: nine configurations
  against WRF real\*4 at tolerance 0 in every history variable (18 `cpu_sp` cases: a short run of 3 steps, ADS of 3
  minutes with history every minute, and a run of 1 h or 6 h each; each with its `cuda_sp_id` twin; `tests/verify/cases/88_fp32_options.py`, references `tests/verify/refs/fp32cov2_refs.txt`,
  data `fp32cov2_data.tar`). The FP32 builds now accept: cudt and bldt, cu_rad_feedback, time_step_sound, dampcoef
  with damp_opt 3, diff_6th_opt 1 / 2, cldovrlp 1 / 3 / 4 / 5 and idcor 1, bucket_mm / bucket_J, prec_acc_dt,
  slope_rad and topo_shading, ysu_topdown_pblmix 0, hail_opt 1 (WSM6), isftcflx 1, iz0tlnd 1, usemonalb, rdlai2d
  (P4: OPA, OPB, 6 h past sunrise); ishallow 1 with Grell-Freitas (GFSH); smooth_option 1 and the adaptive time
  step's target_cfl, target_hcfl, starting / max / min_time_step on the two-way nest (ADS); MYNN's bl_mynn_tkeadvect,
  bl_mynn_cloudpdf 0 / 1, bl_mynn_mixlength 0 / 2, bl_mynn_closure 2.5 / 3.0, bl_mynn_edmf 0, bl_mynn_edmf_tke 1,
  bl_mynn_cloudmix 0, bl_mynn_ess 0, bl_mynn_mixqt 1, bl_mynn_mixscalars 1, bl_mynn_output 1, tke_budget 1,
  sf_mynn_sfcflux_land 2 / 3, sf_mynn_sfcflux_water 3 / 4, grav_settling 1 / 2 and icloud_bl 0 (MYO1, MYO2);
  Noah-MP's dveg 2 / 5, opt_crs 2, opt_btr 2, opt_sfc 2, opt_frz 2, opt_inf 2, opt_rad 1, opt_alb 1, opt_rsf 2,
  opt_snf 2 / 4, opt_stc 2 / 3, opt_tbot 1 and opt_runsrf / opt_runsub 1 / 4 with the P4 physics in daylight (X4OA,
  X4OB; X4L, Noah-MP's defaults with the same physics, is their baseline and adds no value of its own). These cases
  cover 71 option values that FP64 cases run and that no CPU FP32 or CUDA FP32 identity case ran before.
- `cppwrf --check-combination` prints the verdict of a run's option values for an FP32 build after the
  combination's (`--build cpu_sp`, `cuda_sp_id` or `cuda_fast` from any binary; each member of an ensemble);
  `wrf2cppwrf.py` and `cppwrf-check` (text and `--json`) print a notice naming the option values of a namelist that
  no FP32 case runs.
- ctests `verified_options_current` (the table is the cases' and the sources'), `test_verified_options` and
  `verified_options_tool` (the rule in C++ and Python with mutants of the table and of the run), `option_guard`
  (the refusal, the switch and the files' mark in whole runs); `combo_cases` checks every suite run's options through
  the model and compares the model with the Python rule on changed runs.
- Suite: a group's `DROPIN_SETS` lists the options a drop-in case's namelist.input has besides its `DROPIN_LIKE`
  case's (the spectral nudging cases SN4 / SN5, whose `DROPIN_LIKE` case is now FD7); the table generators read
  them, and `wrf_suite.py` fails a drop-in case whose translated configuration does not have a listed option, or
  (an FP32 drop-in case) has another value of an option its rows of `data/verified_options.txt` come from.
- The data releases: a GitHub release holds at most 1000 assets and `data-v1` is full; tars added later are to go to
  the next tar release (`data-v3`; `data-v2` is the packs re-layout). Support for it: the CI planner
  (`tools/ci/circleci_gen.py`, also for GitLab) and `tools/verify/verify_manifest.py` / `verify_my_machine.py` take
  each tar's metadata from the first release that lists the tar, cppwrf-data's `ci/fetch_data.sh` and `suite.yml`
  each asset from the first release that lists it (tested with two local releases). `data-v3` is not published yet:
  every tar of the 1.8.1 CI comes from `data-v1`. Other fetchers (the Kaggle and Colab tools) still read `data-v1`
  only.
- `.github/workflows/install_clean.yml` (with `tools/ci/install_clean.sh`): the documented install routes on clean
  machines. The main commands are taken as INSTALL.md, QUICKSTART.md and VERIFY.md write them (the job fails when such
  a command is not in the documents; some run with arguments appended or a tag or commit substituted, and some steps,
  such as the FP32 self-test and the installs, run directly): source on Debian 13 (CPU FP64 and FP32 builds, unit tests, install, self-tests, the Python package, the
  tarball self-tested without a compiler, the quick start's real-data forecast with WPS, `verify_my_machine --quick`)
  and on Ubuntu 24.04 with GCC 14, the GHCR Docker images (the CUDA image's CPU FP64 self-test only warns on its
  glibc 2.39 hash), Spack 1.2.2 (CPU FP64 built and self-tested, the CUDA form resolved) and the CUDA 13.0 builds
  (compile only). Run before every release (`gh workflow run install_clean.yml`); a push to main or a merge train
  that changes the documents, examples, packaging, drop-in tools or the gates' tables starts it too.
- CPU CI: the ctest tests of a CPU FP32 build (`tools/gcp/run_diff_tests.sh` with `CPPWRF_CTEST_FP32=1`, one more
  job of cppwrf-data's suite workflows; `tools/gcp/suite_status.sh` judges its `ctest_sp.log`). The FP32 option rule
  refuses runs that the FP64 build makes, and until now no CPU CI job ran the ctest tests on an FP32 binary.

### Fixed
- RRTMG longwave: the band-sweep forms of the GPU batch (`CPPWRF_LW_BANDSWEEP=1` / `2`, `2` the CUDA FP32 identity
  build's default) assume RRTMG's g-point layout; tables with another `ngs` / `ngb` now stop the run (use
  `CPPWRF_LW_BANDSWEEP=0`) instead of taking a path that differs from the g-point form's. The shipped tables
  (`data/rrtmg/rrtmg_lw_tables.bin`, `rrtmg_lw_tables_r4.bin`) have RRTMG's layout, so runs with them take the same
  path as before (the check is made once, when the batch is set up; the computation is unchanged). The 22 CUDA FP32
  identity cases that ran on a GPU after the change (on a T4, `sm_75`: the 18 new twins below and P4 3 steps and
  1 h, NWP1 1 h, N3 3 minutes) are identical to WRF real\*4; the build's other cases with RRTMG longwave did not run
  on a GPU in 1.8.1.
- glibc's atan2 on the device (used by the CUDA FP64 GWDO and GSL drag, and through `glibc::clog` by WSM6's and
  Thompson's melting-particle radar reflectivity in CUDA FP64 and CUDA FP32 identity; the CUDA FP32 identity build's
  drag calls atan2f, which did not change): each of its two range tests stays two comparisons (`detail::cmp_lt`);
  nvcc 13.1.115 for `sm_120` had turned them into one `min.f64` and one `max.f64` with one comparison each (the PTX of
  an atan2 kernel: one of each before, none after). The same comparisons on host and device. After the change, at
  tolerance 0 against WRF: on a T4 (`sm_75`) 18 CUDA FP64 GWDO and GSL drag cases and the CUDA FP32 identity NWP1
  1 h; on an RTX PRO 6000 Blackwell (`sm_120`) the same 18 and 16 more (14 CUDA FP64 WSM6 / Thompson radar
  reflectivity, NWP diagnostics and lightning cases, the CUDA FP64 drop-in case MET_SU1 with GWDO, and the CUDA FP32
  identity NWP1 1 h): every CUDA FP64 and CUDA FP32 identity suite case that reaches the device atan2.
- The Kaggle GPU proof tool (`tools/kaggle/kaggle_proof.py`) gives no PASS for a reduced run: a run with modes or the
  CTest batch left out, or whose case lists leave out cases of the candidate's suite (every `cuda_dp` and
  `cuda_sp_id` case must be listed), is PARTIAL; CTest skips and counts are checked (`--ctest-tests dp=N,id=M`); an
  artifact counts only when its receipt matches the plan, the shard, the manifest digest and the latest submission's
  nonce; scratch and log budgets are enforced.
- The FP32 option rule (above), from a review of the release candidate: a default credited by cases where its option
  is switched off (QNSE's mfshconv, radt without radiation, observation nudging's defaults) now counts only where the
  option acts (`acts` rows); num_soil_layers is checked as the layers the model runs (RUC without 9: 6, which no CPU
  FP32 or CUDA FP32 identity case runs); hypsometric_opt is checked as 1 when the input file has no valid attribute
  although the configuration sets 2; in a nested run a `d0N.config` file's `cppwrf.allow_unverified` no longer
  decides for its domain's input-file values (the run's own setting does). The CPU FP32 self-test
  (`examples/selftest/run.sh cpu-fp32`, an idealized case no FP32 case covers) sets `&cppwrf allow_unverified` itself:
  it checks that the build runs.
- CI: `tools/gcp/suite_status.sh` passes a ctest log (diff, ctest, ctest_sp) only when its last `exit` line is `exit 0`
  and its last summary says 100% of N > 0 tests passed (a failing test's output may hold an `exit 0` line), and fails
  a run without `ctest_sp.log` when `NEED_SP=1`; `run_diff_tests.sh` fails a ctest run that found no tests.
- `tools/release/close_release.sh --delete-merged` never deletes the CI configuration branches (`tools/GITLABCI`,
  `tools/CIRCLECI`); the site ledger accepts the deprecated fast CUDA FP32 row without a figure; `GPU_COMMIT_TEXT` (a
  GPU proof over several commits) also ends the index page's CUDA note, which said "on the release commit itself"
  without `GPU_COMMIT`, and `GPU_COUNT` names how many devices ran (ctest close_release_site).
- Tests on FP32 builds (they failed in the CUDA FP32 identity build's ctest at the first 1.8.1 candidate; the rule was
  right, the tests were not): `robustness`, `ensemble`, `dropin_tools` and the translator's 2-step runs pass
  `cppwrf.allow_unverified` on an FP32 build where their analytic, idealized (em_quarter_ss) or R0 runs set option
  values no FP32 case runs
  (what they check is something else); `restart_alarm` and `option_tiers` expect the rule's
  `option=<build>:...:unverified` entries in `CPPWRF_UNVERIFIED_OPTIONS` (in FP32 builds only, the same in the runs
  they compare); `option_tiers`' check that the switch alone changes no byte checks the FP32 refusal and marks in an
  FP32 build instead (an FP64 build still checks the bytes). Found later by the CPU FP32 ctest job:
  `restart_resume`'s output_diagnostics runs and `input_interval` (grid_fdda on SU1's inputs) pass
  `cppwrf.allow_unverified` on FP32 builds.
- CI: `tools/gcp/run_diff_tests.sh` makes no ctest run for a differential test part that plans none of its tests
  ("no tests planned for this part"; the gate checks that every test passed in some part) and fails a part whose
  planned tests the build lacks.

### Documentation
- FP32_IDENTITY / STATUS: WSM6's radar reflectivity in FP32 is compared with WRF real\*4 on 44 levels only (no FP32
  case has the scalar remainder levels of real\*4's 4-level log10 loop).
- README / CITATION.cff: the DOI of version 1.8.0 (10.5281/zenodo.24886360).
- INSTALL / KURULUM, QUICKSTART / HIZLI_BASLANGIC (found by the clean-machine install workflow): `sudo apt update`
  before `apt install`; the CPU FP32 build's build and install commands and its self-test; `git clone ... && cd
  CPPWRF`; the Python package in a virtual environment (`--system-site-packages`; Debian 13 and Ubuntu 24.04 refuse a
  system-wide `pip install`); the releases attach no prebuilt tarballs at present, and how to make one; the quick
  start's packages, `packaging/docker/build-wps.sh` for WPS and the static geography download;
  `packaging/docker/build-wps.sh` installs `link_grib.csh`; the Spack recipe's CPU form, Spack 1.2 and its
  prerequisites (`package.py` no longer says untested).

## 1.8.0 (2026-12-05)

### Added
- aer_opt = 2: calc_aerosol_rrtmg_sw (module_ra_aerosol.F) with aer_aod550_opt = 1 and aer_angexp_opt, aer_ssa_opt,
  aer_asy_opt = 1 (the namelist's values) or 3 (aer_type's Shettle-Fenn tables interpolated in the relative
  humidity), aod_profiler's exponential profile, rrtmg_sw's iaer = 10; AOD5502D, ANGEXP2D, AERSSA2D, AERASY2D and
  AOD5503D in wrfrst; RRTMG shortwave, one domain, fixed time step. Suite cases AER2 (the namelist defaults) and AER2S
  (AOD 0.3, aer_type 3, the three options 3), 3 minutes and 1 h in CPU and CUDA FP64 against WRF -r8 and in CPU
  FP32 (with CUDA FP32 identity twins) against WRF real\*4, and restarted at 30 min in CPU FP64.
- aer_opt = 3 with mp_physics = 28: gt_aod's layer AODs of QNWFA / QNIFA (TAOD5503D, TAOD5502D), then
  calc_aerosol_rrtmg_sw with the spectral properties from the relative humidity. Suite cases M28 (P4 with
  mp_physics 28, aer_opt 0) and AER3 (aer_opt 3), 3 minutes, 1 h and restarted at 30 min in CPU FP64 against WRF
  -r8 -fdefault-double-8 (r8d8), CUDA FP64 twins of the first two; aer_opt = 3 is refused in FP32.
  aer_aod550_opt = 2 and the other *_opt = 2 (auxinput15), aer_opt on nests and with the adaptive time step, and
  swint_opt = 2 (FARMS) stay unsupported.
- The aerosol-aware Thompson (mp_physics 28) on two-way nests from real.exe's mp_physics 28 inputs (wif_input_opt 1,
  aer_init_opt 0: wrfinput_d0N with zero QNWFA / QNIFA / QNBCA / QNWFA2D / QNIFA2D): the nest's input replaces the
  parent's interpolated aerosols and the nest's thompson_init (med_initialdata_input's start_domain) makes its own
  profiles and QNWFA2D emission. Suite cases TAN3W (3 parent steps, 1 h) and TAN3WR (restarted at 30 min, against
  WRF's run resumed there) in CPU FP64 against WRF 4.8.0 -r8d8 on real.exe -r8's inputs and CPU FP32 against WRF
  real\*4 on real.exe real\*4's (wrfref tag mp28n, data mp28n_data.tar), CUDA FP64 and FP32 identity twins. The
  translator no longer refuses wif_input_opt = 1 with nests.
- Surface analysis nudging (grid_sfdda = 1 with grid_fdda = 1; phys/module_fdda_psufddagd.F sfddagd): the lowest model
  levels inside the PBL nudged toward the 10-m wind (scaled to the lowest level in free convection), 2-m potential
  temperature and 2-m mixing ratio (capped at saturation) of OBSGRID's wrfsfdda_d0N, read through auxinput9 every
  sgfdda_interval_m up to sgfdda_end_h, interpolated in time and weighted by the distance to the observations (rinblw,
  the one-pass smoother); with it the upper-air nudging stays above the PBL, as in WRF. Options guv_sfc, gt_sfc, gq_sfc,
  rinblw, sgfdda_* per domain, if_ramping / dtramp_min (WRF's rampdown toward the old analyses), restarts (the analyses
  and AUXINPUT9_ALARM in wrfrst) and nests, on one patch (run.tiles / run.ranks are refused by the model and named by
  the translator; ctest sfdda_decomp_guard). Suite cases SF1 (3 steps, 1 h, restarted at 30 min against WRF's run
  resumed there; the restart check restart_sf1, the files test sf1), SF2 (rampdown), SF3 (without upper-air nudging,
  if_zfac_*, fgdt 2), SF9 (MYJ surface layer) and SFN (N3, both domains) in CPU and CUDA FP64 against WRF -r8, SF1
  (3 steps, 1 h) in CPU FP32 against WRF real\*4 with its CUDA FP32 identity twin (data sfdda_data.tar; the restarted
  SF1, sfdda2_data.tar); the surface analyses of the tests come from tools/fdda/make_wrfsfdda.py (a WRF-readable wrfsfdda_d0N
  built from real.exe's wrffdda_d0N and wrfinput_d0N). Refused: FASDAS (grid_sfdda = 2).
- `cppwrf_ndown` (src/init_real/main_ndown.cpp): WRF 4.8.0's ndown.exe, offline one-way nesting. From the coarse run's
  wrfout_d01 files and the nest's wrfndi_d02 it writes wrfinput_d02 and wrfbdy_d02 identical to WRF's at tolerance 0
  in every variable's stored values, every frame, the variables' order, dimensions and types and every attribute but
  the global TITLE (which names the program), real\*8 and real\*4 (`--precision double|float`): input_history of the coarse grid,
  vert_cor, init_domain_constants, med_interp_domain (every Registry "d" field, the moving nests' interpolation
  kernels, now templated on the precision), vertical_interp (monotone cubic; with the coarse run's levels it keeps
  the values), input_auxinput2, blend_terrain, land use and check_consistency / check_consistency2, rebalance,
  couple / stuff_bdy / stuff_bdytend of U, V, T, PH, MU and every moist and scalar array (ndown couples T and the
  scalars with c1f / c2f). WRF's run_1way.csh workflow on N3's domains with the P4 physics (wrfref tag ndown3,
  data ndown_data.tar): ctest ndown_vs_wrf (both files' NetCDF contents as above, r8 and r4), ctest ndown_guard (the refusals),
  suite cases NDC (the coarse run: 3 steps and 1 h in FP64, 1 h in FP32) and NDF (the fine run on ndown's files:
  3 steps and 1 h) in CPU FP64 and FP32 (CUDA twins defined). Only the references' configuration runs:
  parent_grid_ratio = 3, hypsometric_opt = 2, use_theta_m = 1, hybrid_opt = 2, sf_surface_physics = 2 (Noah) and
  MMINLU = "MODIFIED_IGBP_MODIS_NOAH" (21 categories) in both the coarse history and wrfndi_d02; other values are
  refused (ctest ndown_guard). Also refused: vert_refine_fact other than 1, vert_refine_method, chemistry / tracers,
  a nest whose levels differ from the coarse run's, a nest whose interpolation stencil leaves the coarse grid, land
  use from the category fractions only (land_percentages), the fields WRF interpolates with interp_mask_land_field
  (urban canopy, Noah mosaic, Noah-MP), use_baseparam_fr_nml, max_dom other than 2. WRF 4.8.0's -r8
  ndown.exe stops at its first time (the debug message 'CFV' overflows a 256-character buffer): the real\*8
  references use that build with the buffer at 512 characters (ndown_em.F recompiled with the build's own command;
  the object code of its other routines, vert_cor, vertical_interp, inter, coeff_mon, land_percentages,
  check_consistency / check_consistency2 and init_domain_constants_em_ptr, compared and unchanged).
- FP32 identity cases against WRF real\*4: D0 (WRF's CONUS suite on P2), SU1 (sst_update, 7 h), TN3 / TN3R (Thompson
  on N3, restarted at 30 min), P4 with Grell-Freitas (GFP4), Betts-Miller-Janjic (BMJP4), multi-scale Kain-Fritsch
  (M4), Grell-3D (G3P4), WSM3 (P4W3), WSM5 (P4W5), BouLac (BL4), the RRTM longwave (RRTMP4), observation nudging (OB1)
  and grid nudging (FD1) (data covfp32_data.tar, covfp32fd1_data.tar);
  FP32 tiles (P1, P4, N3, D0, TN3 as 2 x 2 and 3 x 1 tiles; TN3R and D0R restarted, as 2 x 2 tiles) and D0R (D0
  restarted at 30 min, data covtile32_data.tar), each with its CUDA FP32 identity twin; CUDA FP64 twins of 23 CPU
  restart cases and of the D0 restart chain.
- Documentation claims checked against the suite: data/claims.tsv generates STATUS.md's table Implemented (with a
  column of the builds and compositions the suite checks) and USER_GUIDE.md's "Suite checks per option"; ctest
  docs_claims_current fails a claim that no suite case backs.
- Tools: tools/release/close_release.sh (the GitHub release, DOI and site steps after a tag), CI submitters for
  GitLab (tools/ci/gitlab_submit.sh, .gitlab-ci.yml) and CircleCI (tools/ci/circleci_submit.sh), remote builds on a
  cloud VM (tools/gcp/buildbox.sh).
- Verify CPPWRF on your own machine (docs/VERIFY.md, Turkish docs/tr/DOGRULA.md): `bash
  tools/verify/verify_my_machine.sh` builds the source tree, fetches the curated cases' files (tools/verify/
  verify_cases.json: two ideal cases, P1 FP32, P4 FP64 and FP32, N3, the drop-in restart from WRF's wrfrst; `--quick`
  the first three; `--gpu` also their CUDA twins) from the public data release data-v1 by HTTP range requests, each file
  checked against its sha256 in tools/verify/verify_data.tsv (made by tools/verify/verify_manifest.py), and compares
  CPPWRF's output with WRF's at tolerance 0 through wrf_suite.py. It ends with VERIFIED, MISMATCH or NOT VERIFIED;
  missing or altered data, a skipped case or less compared than the case list expects is never VERIFIED (ctest
  verify_tool). The report holds no host name, user name or path. The workflow verify_clean.yml runs it in clean Debian 13 and Ubuntu 24.04 containers.

### Fixed
- FP32 radar reflectivity with WSM6 (do_radar_ref = 1, and nwp_diagnostics = 1 which sets it): REFL_10CM / REFD_MAX
  differed from WRF real\*4 in the last bits. WRF real\*4's physics_mmm/mp_radar.F90 computes radar_init's three
  4-trip wgamma loops with one 4-lane libmvec expf each (CPPWRF used the scalar expf: Gamma(4) and Gamma(7), i.e. xcrg(1),
  xcrg(3) and xcrg(4) of rain, snow and graupel, 2 ulp and 1 ulp off), refl10cm_wsm6's final log10 loop runs 4 levels per pass (CPPWRF used pairs), and at melting levels the constants
  gfortran folds in real\*4 (PI5, lamda4, m_w_0, m_i_0, K_w from REAL literals) and the REAL exponent (1./3.) of the
  melting particle's diameter (rayleigh_soak_wetgraupel) are WRF real\*4's.
  Thompson's module_mp_radar.F keeps the scalar expf. FP64 is unchanged (its objects are byte-identical).
  nwp_diagnostics = 1 with WSM6 now runs in FP32: suite case NWP1 FP32 (`real_nwp1_fp32_cpu_1h`, 1 h, with its CUDA
  FP32 identity twin) against WRF real\*4 at tolerance 0. nwp_diagnostics with Thompson stays FP64 only, and
  do_radar_ref = 1 with another scheme than WSM6 stops the FP32 build unless `cppwrf.allow_unverified` (no real\*4
  reference; the files are then marked); the translator warns.
- FP32 sea-ice albedo / emissivity at the start: landuse_init compared XICE with the double 0.02 instead of WRF
  real\*4's REAL 0.02 (0.019999999553); a point with XICE exactly 0.02f took the open-water branch. FP64 unchanged.
- Verify on your own machine (tools/verify/verify_my_machine.py): every binary, built or given with --cpu-dp ...
  --cuda-sp-id, is identified by `cppwrf --version` (which now also prints the build key: cpu_dp, cpu_sp, cuda_dp,
  cuda_sp_id, cuda_fast) and refused when it is another backend, precision or build than the one it runs as (a CPU
  binary given as --cuda-dp passed the GPU twins before) or comes from another commit than the source tree's; GPU
  twins are held to their CPU case's counts (they were held to 1 frame, 1 variable, 1 file); a PASS line that says
  something was "not compared" or leaves out variables verify_cases.json does not list for the case (`uncounted`) is
  refused; --cmake-arg cannot set the build-key options (CPPWRF_DOUBLE, CPPWRF_ENABLE_CUDA, ...) or an initial cache,
  each configuration starts from a fresh cache (`cmake --fresh`) and the cache must hold the build's values; the
  report's compilers, C++ flags and CPPWRF_* options come from each build's directory (the conditions are judged on
  the build's compiler, a given binary without its CMakeCache.txt is marked outside them), the source line counts
  untracked files, and the caller's CPPWRF_* environment variables are cleared for the builds and the cases and
  named in the report. In a source archive (no git checkout) the binary's commit is noted, not compared. The report
  file writes the work directory as <work>, the source tree as <source>, the home directory as ~, other paths as
  their last component and the user name as <user> (the console and the logs keep the paths; it held the compilers'
  paths and, in a refusal or a mismatch, the work, log and binary paths). `--cmake-arg -DNAME=VALUE`, the documented
  form, stopped with an argument error (argparse took the value for an option): the tool now joins it to
  --cmake-arg=VALUE. ctest verify_tool covers each refusal, the report's paths and --cmake-arg.
- Native restart: the options record of restart_<step>.nc skips the `cppwrf.` section (`cppwrf.allow_unverified`
  changes no value), so a run resumed with allow_unverified reads a restart file written without it.
- A nest's QNWFA2D with mp_physics 28 when its wrfinput holds QNWFA / QNWFA2D: the file's zeros replaced the emission
  of the nest's own aerosol profile (WRF keeps the emission thompson_init writes after reading the input); a nest
  input with QNWFA but without QNWFA2D took the parent's interpolated emission instead of its own.
- FP32 km_opt = 3 (smag_km) with mix_isotropic = 0: the deformation's square root follows WRF real\*4's compiled
  code, which takes sqrtps for the iteration pairs of the i loop (the groups of 4 and a 2-lane epilogue) and powf only
  for an odd last iteration; 1.7.2 took powf for every iteration past the last group of 4. With mix_isotropic = 1
  (groups of 4, scalar remainder) and in FP64 nothing changes. XKMH / XKMV / XKHH / XKHV can change in the last bit at
  the two points after the i loop's last group of 4 when its length mod 4 is 2 or 3. Unit test test_smag_km_lane.
- NSSL 2-moment microphysics (mp_physics 18 / 17) with nwp_diagnostics = 1: HAIL_MAX2D and HAIL_MAXK1 stayed 0.
  nssl_2mom_driver's hailmaxd now runs for every row and step after the effective radii (the largest graupel / hail
  diameter of the column and at the lowest level, with the shape parameters alphar / alphah / alphahl), CPU and CUDA,
  as WRF; diagnostic_output_nwp's resets follow it. Suite case N18VH (N18V with nwp_diagnostics = 1, 54 min, every
  NWP maximum at tolerance 0) in CPU and CUDA FP64 (data port_nsslhail_data.tar).
- RRTM longwave (ra_lw_physics = 1) in the FP32 builds: computed in float as WRF real\*4 (REAL arithmetic, expf /
  logf / powf, MM5ATM's 4-lane vector powf, the lookup and g-point tables built in REAL from WRF real\*4's
  RRTM_DATA; the trace gases REAL(8) as in WRF), no longer in double; an 8-byte RRTM_DATA_DBL given to an FP32 build
  is refused. FP64 unchanged. Column test tests/phys/ra_rrtm_lw (test_phys_rrtm_lw) runs RRTMLWRAD against the C++
  columns (WRF -r8 and, with WRF_R4_DIR, real\*4; clouds, ice / no ice, warm rain, ghg_input 0 and 1), every output
  at tolerance 0; suite cases real_rrtmp4_fp32_cpu(\_1h) and their CUDA FP32 identity twins against WRF real\*4.
- FP32 builds, WSM3 / WSM5 (mp_physics 3 / 4): wsm5init's constants (qc0, qck1, precr2, roqimax, rsloperbmax) folded
  in REAL as WRF real\*4 does, not in double and then rounded (1 ulp each). Column test tests/phys/mp_wsm35 also
  against WRF real\*4.
- FP32 builds, Grell-Freitas (cu_physics 3): the zu profile's powf in WRF real\*4's 4-lane vector form (as the FP64
  build follows WRF -r8's 2-lane pow); column test test_phys_gfl against WRF real\*4 and -r8 -fdefault-double-8.
- FP32 builds, fractional sea ice: landuse_init's ALBEDO / EMISS blend (and ALBD / 100., SFZ0 / 100.) in REAL, as WRF
  real\*4; it was computed in double (unit test test_landuse_seaice). FP64 unchanged.

- Drop-in restarts (cppwrf-wrf, cppwrf-check, cppwrf-run with restart = .true.): the namelist is translated as a resumed
  run instead of with restart stripped, so hrrr_cycling = .false. with skebs / sppt / rand_perturb is refused there
  too (WRF draws new seeds; it ran with the restart file's), and a DFI setting or fine_input_stream = 2 that WRF
  ignores on a restart is no longer refused.
- hrrr_cycling = .false. with skebs / sppt / rand_perturb in a run translated with restart = .false. and resumed later
  (`--set run.restart_file=...`, WRF's wrfrst or CPPWRF's own file): the translator now writes
  `[stoch] hrrr_cycling = false`, and the model refuses such a resume before reading any input (WRF draws new seeds
  from the namelist there, module_stoch.F; CPPWRF keeps the restart file's). Runs with the default hrrr_cycling =
  .true. are unchanged.
- WRF files of a run without namelist.input (an INI run with no namelist.input in real.dir or output.wrf_namelist):
  aer_opt, aer_type, aer_aod550_opt / val, aer_angexp_opt / val, aer_ssa_opt / val, aer_asy_opt / val and swint_opt
  now reach the WRF-file writer as the other options do, so wrfout / wrfrst carry AER_OPT ... SWINT_OPT of the run and
  the aer_opt package variables (AOD5502D ... AOD5503D in wrfrst); they had AER_OPT = 0 and no such variables.
  Runs with namelist.input (every suite case, the drop-in) are unchanged: the namelist's values win.
- [ensemble] members with IEVA and an unverified km_opt (cppwrf.allow_unverified): each member's files now carry
  zadvect_implicit:km_opt=N:unverified (the mark went to the process's entry, which members' files do not read).
- CPPWRF_VERIFIED_COMBOS_EXTRA (a test hook whose rows count as verified): the model prints a warning naming it and
  every wrfout / wrfrst file carries verified_combos_extra in CPPWRF_UNVERIFIED_OPTIONS.
- cppwrf-check prints the verified-combination verdict per build and exits 1 when no build verifies the combination
  and allow_unverified is not set (it printed nothing and ended "CPPWRF runs this namelist").
- Moving nests writing restart files with cppwrf.allow_unverified: the files now carry
  moving_nest_restart:unverified in CPPWRF_UNVERIFIED_OPTIONS (a warning only before).
- Translator: aer_type / aer_*_opt / aer_*_val with aer_opt other than 2 are inactive in WRF and no longer an error;
  aer_opt = 3 warns that it runs in FP64 only.
- cmake --install and the container recipes install cppwrf_ndown.
- The quick start (examples/quickstart, the containers' `quickstart`) runs one domain: WRF's default nest with the
  CONUS suite is not verified in the FP32 builds, which stopped the default `gpu-fp32` mode.
- Documentation claims: suite.layout_restart cases (two layouts' restart files compared, nothing resumed) no longer
  back a "restarted" claim (hybrid_opt 0, periodic boundaries, Kessler and the ideal cases lose it); claims backed by
  slow suite cases only are marked.
- FP32 sst_skin = 1 and tmn_update = 1: three constants of the skin SST (znuw\*\*3, zkw\*\*2, (an + 1.) / an) and the
  deep soil temperature's 1. - tconst were the double values rounded to float, 1 ulp off WRF real\*4's REAL
  arithmetic; they are now WRF real\*4's values (SSTSK, then TSK and the whole state at water points; TMN at the end
  of a day). FP64 is unchanged. Suite cases SKV (3 steps, 1 h), SKU (3 steps, 7 h) and SKN (3 parent steps, 1 h,
  restarted at 30 min) in CPU FP32 against WRF real\*4 at tolerance 0, with CUDA FP32 identity twins (data
  skin32_data.tar).
- Noah-MP on a two-way nest: the parent's ISNOW (number of snow layers) under the nest was never fed back (the
  feedback's list of integer fields named it ISNOWXY, its Registry name, where the file name ISNOW is compared; PGS
  likewise). Where a snow layer formed, merged or melted at different steps on the two grids, the parent's Noah-MP ran
  on layer arrays that did not match its layer count. ISNOW and PGS are now fed back at every parent step as in WRF
  (copy_fcni / copy_fcnm). Noah-MP's snow initialisation sets ZSNSO from the top snow layer down only, as WRF's
  NoahmpSnowInit: on a nest the slots above it keep the parent's ZSNSO interpolated by med_interp_domain
  (interp_mask_field), which CPPWRF now gives them (they were 0; output only, the model does not read them). Noah-MP
  on nests in a decomposed run (run.tiles / MPI) is refused (no case). Suite case NMPSN (NMPN3 with snow edited over
  the nest, 3 parent steps and 1 h).
- Nests: WRF runs phy_init twice on a nest at its start and again on the parent when the nest opens, also with
  feedback = 0 (med_nest_initial's start_domain calls, share/mediation_integrate.F:811 and :852). CPPWRF repeated it
  on a two-way parent only. The second pass differs from the first where the first changed its own inputs: the lake
  model's lakeini takes the ice of a lake point with XICE > 0.5 (XICE = 0, XLAND = 2), so WRF's second
  landuse_init gives open-water ALBBCK, ALBEDO, EMBCK, EMISS, Z0, ZNT, MAVAIL, THC and XICEM = 0 there, where CPPWRF
  kept the sea-ice values on the nest and on a one-way parent, and XICEM on a two-way parent. The second phy_init now
  runs on the nest and on the parent whatever feedback is. A lake point with lake ice whose LU_INDEX is not the water
  category is refused on nested domains (the model's IVGTYP stands for LU_INDEX there). Suite cases LKIN and LKINO
  (LKN3 with lake ice at lake points of both domains, two-way and one-way, 3 parent steps and 10 min).
- NMPSN, LKIN and LKINO also in CPU FP32 against WRF real\*4 at tolerance 0; all with CUDA twins (FP64 and FP32
  identity); data nestice_data.tar (tests/verify/refs/nestice_refs.txt, nestice_prep.sh).
- A nest's own `feedback`, `smooth_option`, `spec_bdy_width` or `blend_width` ([d0N] or domains.d0N_*) different from
  the [domains] value is refused: WRF has one value of each for the run (domain 1's), and the files' attributes hold
  one value. Domain 1's own value ([d01], domains.d01_*) is refused the same way (it was dropped, or forwarded to
  domain 1 only for spec_bdy_width). ctest nest_guard (also Noah-MP on a nest in a tiled run and a lake point with
  lake ice outside the water category).
- Noah-MP: ZSNSO is on WRF's input stream (real.exe and cppwrf-real write it, zero, with sf_surface_physics = 4).
  WRF reads it from the wrfinput when the file has it, so the slots above the top snow layer, which NoahmpSnowInit
  leaves, keep the file's values; on a nest the file's ZSNSO replaces med_interp_domain's (input_input after the
  interpolation). CPPWRF ignored the file's ZSNSO and gave a nest the parent's interpolated values whatever its
  input held (NMPSN's inputs, from real.exe with Noah, have no ZSNSO). Suite case NMPSZ (NMPSN with non-zero ZSNSO
  in both wrfinput files, 3 parent steps, FP64 and FP32 with CUDA twins; nestice_data.tar).
- Noah-MP's init took FNDSNOWH from whether the wrfinput has SNOWH; WRF's phy_init passes FNDSNOWH = .true. always
  (module_physics_init.F). On a domain whose wrfinput lacks SNOWH, the second phy_init after a two-way nest's feedback
  replaced the fed-back SNOWH with SNOW x 0.005; it is now kept as in WRF (real.exe always writes SNOWH: no case
  changes).
- Two-way nests with the single-layer urban model: UTYPE_URB (Registry UTYPE_URB2D, copy_fcni) was not fed back. In
  a fresh run the parent's second urban_var_init recomputed it from the fed-back IVGTYP; a run resumed from wrfrst
  files with feedback switched from 0 to 1 kept the parent's own urban type where the nest's land use is urban and the
  parent's is not (the urban model then read its tables at type 0). ctest nest_urban_feedback.

### Changed
- Combinations without a WRF reference are refused instead of run: BEP and BEP+BEM in decomposed runs (run.tiles /
  run.ranks), with fractional_seaice = 1 or a surface layer other than sf_sfclay_physics = 1, on a wrfinput with
  NUDAPT morphology at an urban point (HEIGHT_HISTOGRAMS, BUILD_AREA_FRACTION, BUILD_SURF_RATIO or BUILD_HEIGHT > 0;
  BEP's NUDAPT branch is not ported) or with the urban classes 1 / 3; the 1-D ocean mixed layer with
  fractional_seaice = 1; IEVA (zadvect_implicit = 1) with the adaptive time step, WENO advection, moist_adv_opt /
  scalar_adv_opt 0, km_opt 2 / 3 or passive tracers (model and translator); IEVA with any other km_opt than 2, 3 or
  4 runs only with allow_unverified (its files then marked), km_opt 4 being the suite's (IEV, IEVK);
  hrrr_cycling = .false. on a restart with skebs, sppt or rand_perturb (the translator for a namelist with
  restart = .true., the model for a run resumed from a restart file, see Fixed; it is no longer listed as an option
  without effect). ctest combo_guard.
- Only verified combinations run: data/verified_combos.txt (generated by tools/verified_combos.py from the suite
  cases; ctest verified_combos_current) lists each suite run's build, composition (nest, moving, restart, decomposed,
  adaptive, dfi) and every domain's physics selectors; a run whose schemes have not run together, or not in this
  build with its composition, stops at start-up with the reasons and the nearest verified combination
  (USER_GUIDE.md, "Verified combinations"). `cppwrf.allow_unverified = true` (`&cppwrf allow_unverified = .true. /`)
  runs it with a warning and marks every wrfout / wrfrst file in CPPWRF_UNVERIFIED_OPTIONS; `cppwrf
  --check-combination` prints the verdict without running. HIP builds have no verified combination. The check is not
  a comparison of the run itself with WRF: it accepts a run whose schemes and features the suite's cases have covered,
  together and per scheme (USER_GUIDE.md's rules); tolerance 0 is the result of the suite's named comparisons.
- Refused by the model and the translator: the adaptive time step on a nested run that reaches a lateral boundary
  time; fine_input_stream = 2 with more than two domains, a one-way nest, the MYJ / QNSE surface layers, a land
  surface model other than Noah, cumulus other than Kain-Fritsch, km_opt 2 / 3 or a microphysics with number
  concentrations; on moving nests, vortex following with Thompson, (New) Tiedtke or MYJ, a cu_physics differing from
  domain 1's, Tiedtke / New Tiedtke with cudt > 0, Noah with rdmaxalb = .false. (and, model only, Noah on NLCD40 land
  use); a nested run without [time] dt (unless adaptive); a nest time step that rounds to 0.
- CUDA builds: diagnostic sums (Reducer) in two phases, the values in parallel and then added in the CPU build's
  order (the same bits; CPPWRF_REDUCER_ONEPASS=1 or a device too small for the value buffer: the one-pass form);
  cal_deform_and_div's edge copies as (edge position, level) launches and KCoefW / KMuTCol / KWSolve / KWW in chunks
  of 8 levels in the builds that round every operation (CPPWRF_DYN_GATHER=0: the level loops). Opt-in switches for
  measurements: CPPWRF_COLUMN_BLOCK below 32 columns, CPPWRF_KF_COLUMN_BLOCK, CPPWRF_SW_GPOINT_PAD /
  CPPWRF_LW_GPOINT_PAD, CPPWRF_LW_BANDSWEEP = 1 (the RRTMG longwave per band with the levels outer; form 2 under
  Performance). The outputs are unchanged (unit tests compare both forms byte for byte).

### Performance
- CUDA FP32 identity build: RRTMG longwave's rtrnmc per (column, band) with the levels outer and the band's
  g-points in registers (rrtmg_lw_bandsweep2) is the default (CPPWRF_LW_BANDSWEEP default 2 in this build only;
  src/phys/ra_rrtmg_lw/rrtmg_lw_batch.cpp). The CUDA FP64, fast CUDA FP32 and CPU builds keep the per-g-point form
  (default 0). CPPWRF_LW_BANDSWEEP = 0 / 1 / 2 still selects a form in every CUDA build; the CPU builds run the
  RRTMG longwave's column form and do not read it (only the unit test test_lw_bandsweep runs the batch forms there). The outputs are byte-identical in
  every form (ctest test_lw_bandsweep; suite cases of tests/verify/cases/87_gpu_switches.py run the other forms
  against the same WRF references at tolerance 0). Measured on the Colab G4 (RTX PRO 6000 Blackwell, sm_120, CUDA
  13.1.115), d01 steady time per step (mean after step 10, diagnostics off, median of 3 runs), form 2 against form
  0: P4 -14.4 %, C4 (6 h, nest) -7.5 %, M15 -3.1 %, C1p -1.7 %; the output files' sha256 of these runs identical in
  all forms.
- CPPWRF_SW_GATHER = 1 (opt-in, default 0 in every build): RRTMG shortwave's g-point kernel with layer-chunk
  gathers (rrtmg_sw_gpoint_gather; byte-identical, ctest test_sw_gather). On the Colab G4 it gives -2.3 % on C4 in
  the FP32 identity build (-4.6 % together with CPPWRF_SW_GPOINT_PAD = 16) and +2.9 % on C4 in the FP64 build, so it
  stays off. Suite cases may set a run-time switch (`suite.env=CPPWRF_NAME=VALUE`, straight runs only).

### Deprecated
- The fast CUDA FP32 build (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`: FMA contraction and CUDA's math library) is
  deprecated and will be removed in 1.9.0; CMake warns when it is selected. The default CUDA FP32 identity build
  stays. The fast build is not part of the 1.8.0 GPU proof (its last results are 1.7.4's).

## 1.7.4 (2026-12-04)

### Added
- NOAA/GSL orographic drag (gwd_opt = 3, phys/module_bl_gwdo_gsl.F: large-scale and small-scale gravity wave drag,
  flow blocking, topographic form drag) with gwd_diags 0 / 1 (the drag's parts DTAUX3D_LS ... DVSFCG_FD in wrfout and
  wrfrst), on one domain with the YSU PBL: suite cases GS (3 steps, 3 h) and GS0 (gwd_diags 0; 3 steps, 10 min) in
  CPU and CUDA FP64, GSR (1 h, restarted at 30 min against WRF's restarted run) in CPU FP64, GS (3 steps, 1 h) in
  CPU FP32 against WRF real\*4 and in the CUDA FP32 identity build (data
  gslgwd_data.tar; synthetic GSL statistics on G2's wrfinput), column test tests/phys/bl_gwdo_gsl. The translator
  passes gwd_opt 3 and gwd_diags 1; other PBL schemes and nests with gwd_opt 3 are refused (translator and model).
- Shin-Hong scale-aware PBL (bl_pbl_physics = 11, phys/physics_mmm/bl_shinhong.F90) with the revised MM5 surface
  layer: shinhong_nonlocal_flux, shinhong_scu_mixing (not with the nonlocal flux), shinhong_ke_dissipation, the TKE
  diagnostic TKE_PBL / EL_PBL; one domain, FP64 and FP32 on one patch, tiles in FP64 (MPI ranks share the patch
  code, not run in the suite). Shin-Hong follows WRF's fix of the
  uninitialised input TKE (wrf-model/WRF PR #2376, in v4.8.1); stock WRF 4.8.0 output of TKE_PBL and EL_PBL is not
  reproducible there, the verification references are WRF 4.8.0 with that one patch (wrfref flavors r8shfix /
  r4shfix). Suite cases SH, SHO (3 steps, 1 h) in CPU FP64, CUDA FP64, CPU FP32 against WRF real\*4 and the CUDA
  FP32 identity build, SHR (restarted at 30 min against WRF's restarted run) in CPU FP64, SH (1 h) as 2x2 and SHO
  (3 steps) as 3x1 tiles in CPU and CUDA FP64, every
  wrfout variable at tolerance 0 (data shinhong_data.tar); column test tests/phys/bl_shinhong (WRF -r8 and real\*4).
  The translator passes bl_pbl_physics 11 and its options; nests and other surface layers are refused.
- BEP with the building energy model, BEP+BEM (sf_urban_physics = 3, module_sf_bep_bem.F and module_sf_bem.F), with
  the Noah LSM and the YSU PBL on one domain: BEM's URBPARM.TBL entries (COP ... PV_FRAC_ROOF, HSEQUIP, GR_FLAG),
  the window albedo of init_para, urban_var_init's BEP+BEM state (the building types' walls, windows, floors, ground,
  indoor air temperature and humidity, the road and roof water depths), lsm's BEP_BEM block (BEP1D with windows,
  direct and diffuse shortwave, road and roof moisture fluxes, BEM's rooms, ventilation and air conditioning, the
  humidity source b_q_bep, the SF_AC / LF_AC / CM_AC / SFVENT / LFVENT diagnostics). Green roofs (GR_FLAG = 1) and
  roof photovoltaic panels (PV_FRAC_ROOF > 0) are refused. Suite case BM4 (P4 with BEP+BEM, 3 minutes and 1 h) in CPU
  FP64 against WRF real\*8 and in CPU FP32 against WRF real\*4 (wrfref tag bep-20261202T2251Z; data bem_data.tar),
  CUDA FP64 and FP32 identity twins; the column test tests/phys/sf_bep runs SUBROUTINE BEP_BEM against bep_bem1d
  (-r8 and real\*4, every output and state value of 24 points over 6 steps, three seeds) and tests/phys/suite has
  the SUITE_URBAN=3 variant. The translator translates sf_urban_physics = 3 with Noah and YSU on one domain.
- BEP with the BouLac PBL (bl_pbl_physics = 8): BOULAC's flag_bep terms (the urban TKE sources, length scales,
  surfaces and volumes, the BEP source terms of momentum, heat and moisture, dlg_bep written back). Suite case BPL4
  (BP4 with BouLac, 3 minutes and 1 h) in CPU FP64 against WRF real\*8, with CUDA FP64 twins. BEP+BEM with BouLac
  stays refused (no reference).
- Restarts with BEP and BEP+BEM: their state (Registry r: TRB_URB4D ... LFG_URB3D, TSK_RURAL and the green-roof state
  urban_var_init sets) in CPPWRF's restart files and read from WRF's wrfrst files (DG_URB4D, QGR_URB4D, TGR_URB4D by
  their stream names; HEIGHT_HISTOGRAMS written as 0 without NUDAPT morphology); a wrfrst resume goes through
  urban_var_init's restart path, which leaves the multi-layer state as the file has it. Suite cases BP4R (CPU FP64
  and FP32) and BM4R (CPU FP64) restarted at 30 min against WRF run in two parts, BP4 and BM4 resumed from CPPWRF's
  own restart file (CPU FP64 and FP32) against the uninterrupted runs; CUDA twins.
- RRTMG cloud fractions icloud = 2 (cal_cldfra2) and icloud = 3 (cal_cldfra3: G. Thompson's scale-aware RH cloud
  fraction, which also adds sub-grid cloud water and ice to the radiation's copies of qc / qi; find_cloudLayers'
  fatal "problem in temperature profile" stops the run as in WRF), with RRTMG longwave and shortwave on one domain;
  refused with cu_rad_feedback, bmj_rad_feedback, the MYNN subgrid clouds (icloud_bl = 1), mp_physics 0 and 5
  (icloud = 3 also 1 and 3: no ice) and on nests (model and translator). Suite cases ICL3 and ICL2 (3 minutes, 1 h):
  P4 at 06 UTC in CPU and CUDA FP64 against WRF -r8 and in CPU FP32 / CUDA FP32 identity against WRF real\*4; ICL3
  restarted at 30 min in CPU FP64 (aerrad_data.tar; AER1's Tegen climatology files in aerrad_tables.tar).
- swint_opt = 1: the surface shortwave (SWDOWN, GSW, SWDDIR, SWDDNI, SWDDIF) interpolated in the cosine of the
  solar zenith angle on every step between the radiation steps (update_swinterp_parameters, interp_sw_radiation),
  its state BB, BX, GG, GX, COSZEN_REF, SWDOWN_REF and SWDDIR_REF in wrfrst; with the RRTMG shortwave, one domain
  and the fixed time step. Suite case SWI1 (radt = 7; 3 minutes, 1 h) in CPU and CUDA FP64, CPU FP32 and CUDA FP32
  identity, restarted at 30 min between two radiation steps in CPU FP64. swint_opt = 2 (FARMS) stays unsupported.
- aer_opt = 1: the Tegen monthly climatology of six aerosol types (aerosol*.formatted of the run directory) in the
  RRTMG shortwave: aerosol_in (bilinear in latitude / longitude once), aer_time_int and aer_p_int per radiation call
  (the layer AODs and AODTOT, a wrfrst field), rrtmg_sw's iaer = 6 optical properties from swaerpr's band ratios in
  spcvmc_sw (CPU column and GPU batch); RRTMG shortwave, one domain, fixed time step. Suite case AER1 (3 minutes, 1 h) in CPU
  and CUDA FP64, CPU FP32 and CUDA FP32 identity, restarted at 30 min in CPU FP64. aer_opt = 2 and 3 stay unsupported.
- The 3-D PWP ocean (sf_ocean_physics = 2, phys/module_sf_3dpwp.F; Price et al. 1994, Lee and Chen 2013): omlinit,
  then DPWP at itimestep 1 and every omdt minutes after the land surface model (upwind horizontal and centred
  vertical advection, the pressure gradient of the density anomaly, radiation boundaries and the PWP column mixing on
  ocean_levels levels; TSK = OM_TMP at the water points; dx or dy below 3 km: TSK from OM_TMP only, a branch no case runs) with the
  revised MM5 surface layer and Noah (Noah-MP is refused: no case), on one real-data domain without tiles or MPI
  ranks (WRF's DPWP depends on the patch); the OM_\* fields (OM_TMP, OM_S, OM_U, OM_V, OM_DEPTH, OM_TINI, OM_SINI, OM_LAT, OM_LON,
  OM_ML) come from the wrfinput of WRF's real.exe run with sf_ocean_physics = 2 and the ocean_z / ocean_t / ocean_s
  profile, and are history and restart fields. Suite cases PWP1, PWP2 (omdt 3 min, 20 levels, isftcflx 1) on P4,
  PWPV (V1, Bay of Bengal, isftcflx 1), restart_pwp1 and PWP1 restarted at 30 min in CPU / CUDA FP64 against WRF -r8;
  PWP1 (3 minutes, 1 h and restarted) in CPU FP32 against WRF real\*4 and CUDA FP32 identity (wrfref tags pwp1 /
  pwp2; data pwp_data.tar). The translator passes sf_ocean_physics = 2, omdt and ocean_levels on.
- Not ported: the 3-D PWP ocean on nests, with tiles / MPI ranks and in cppwrf_real (real.exe's OM_\* fields).
- SMS-3DTKE, the scale-adaptive 3-D TKE scheme (km_opt = 5 with diff_opt = 2 and bl_pbl_physics = 0; WRF 4.8.0
  module_diffusion_em.F: nonlocal_flux, free_atmos_length, meso_length_scale, tke_km's km_opt 5 branch, tke_rhs's
  nonlocal buoyancy and dissipation length, vertical_diffusion_implicit), with the revised MM5 (sf_sfclay_physics = 1)
  and the MYNN (5) surface layers, its restart fields GAMU / GAMV, in FP64 and FP32 (identity with WRF real\*4), CPU
  and CUDA: suite cases SMS1 (3 steps, 1 h, restarted at 30 min, restart check restart_sms1, FP32) and SMS5 (3 steps,
  1 h) against WRF -r8 / -r8 -fdefault-double-8 / real\*4 (data sms3d_data.tar); the differential test
  tests/dyn/sms3dtke against WRF's own routines (r8, r4, CUDA FP64, CUDA FP32 identity). libmvec's vector tanh /
  tanhf (src/core/libmvec_tanh.hpp, test_libmvec_tanh). Refused: nests, run.tiles / run.ranks, adaptive time step,
  ideal cases, isfflx other than 1, sf_sfclay_physics 0 and 91 (accepted by WRF, not verified), zadvect_implicit
  (IEVA; not proven together), cu_physics = 11 (fatal in WRF).

### Fixed
- km_opt = 2 (tke_km): MAX(tke, tke_seed) returns the operand WRF's object code returns on a signed-zero tie (tke
  -0.0 against tke_seed 0.0) or a NaN (the final RTL of the r8, r8d8 and r4 builds gives the same operand choice):
  tke with mix_isotropic = 0; with mix_isotropic = 1 tke_seed in the vectorised loop's lanes and tke in its scalar
  remainder (the FP32 build's 4-lane split is inferred from the loop's other vectorised calls, not read from an r4
  object). Only the sign of a zero
  XKMH / XKMV / XKHH / XKHV (mix_isotropic = 1) changes. Unit test test_tke_km_tie, on the host and the device.
- Tests: tests/verify/ctest_data.txt stages suite_data.tar and n3_data.tar, so the seven ctests input_interval,
  fp32_guard, nest_guard, kessler_sr_resume, ensemble_cumulus, restart_resume and tile_nest_stress run instead of
  skipping when no other test stages those archives.
- lightning_option in an MPI run started without run.ranks (mpirun alone or CPPWRF_RANKS) is refused, as with
  run.tiles / run.ranks: the check read the configuration keys only and let the CRM options run on patches with the
  domain's indices (cases::decomposed_run; unit test test_decomposed_run).
- DFI with microphysics and no column physics: the forward stage's and the forecast's start reset RAINNCV, SNOWNCV,
  GRAUPELNCV (phy_init) and RAINNC, SNOWNC, GRAUPELNC (mp_init) as WRF's start_em does; the forecast started with the
  forward stage's accumulations. Suite cases MP6N (P4's WSM6 alone) and DFI3MP (the same with DFI3's TDFI) in CPU and
  CUDA FP64 against WRF -r8 (data rev173_data.tar).
- dfi.opt in an ensemble is refused (also for one member run alone with ensemble.member): the members ran without
  the filter while their files named DFI_OPT, and `ensemble.member = I` filtered (ctest ensemble).
- DFI: the model refuses cu_physics, bl_pbl_physics, sf_sfclay_physics other than 0 / 1, sst_skin, cu_rad_feedback
  and p_lev_diags / z_lev_diags, as the translator does: phy_init_dfi has no stage-start initialisation of MYJ, the
  Eta surface layer or (New) Tiedtke (the moving nests' check, which DFI shared, accepts them; ctest dfi_guard).
- lightning_option 11 with cudt > 0: CPPWRF's own restart file carries KTOP_DEEP (Grell-3D's cloud top of the last
  cumulus step, read by the flash rate at every step), so a run resumed from it continues the uninterrupted run; a
  wrfrst resume is unchanged (WRF's KTOP_DEEP is no restart field). Suite cases LTN11C (cudt 5, 1 h) and LTN11C
  resumed at 30 min from the native restart file, against WRF -r8 (data rev173_data.tar).
- A nest without PBL (bl_pbl_physics = 0) with the QNSE surface layer (sf_sfclay_physics 4) is refused by the model and
  the translator: WRF's QNSESFC reads TKE_PBL, which the package qnsesfcscheme does not allocate. The MYJSFC refusal on
  such a nest names its real reason (myjsfcscheme allocates TKE_PBL, which no PBL scheme computes there: not proven).
- &stoch scheme switches (skebs, stoch_force_opt, sppt, rand_perturb, spp, spp_conv, spp_pbl, spp_lsm) other than 0
  / 1 are refused by the model and the translator: WRF turns a package on for any non-zero value but updates the SPP
  patterns for 1 only, where CPPWRF took any non-zero value as 1.
- The translator refuses what only the model refused: dfi_opt with do_radar_ref or nwp_diagnostics; spp (or spp_pbl)
  with MYNN and spp (or spp_lsm) with RUC; fine_input_stream = 2 on a nest with urban, the lake model, a land
  surface model other than 0 / 1 / 2, MYNN or mp_physics 28 / 38.
- spp_pbl (or spp) with gwd_opt = 3 is refused before any input is read: the model's check read phys.gwd_opt, but the
  key is dyn.gwd_opt, so the combination was not refused; the translator refuses it too (ctest combo_guard).
- aer_opt = 1 with the adaptive time step is refused by the model as by the translator (proven with the fixed time
  step only; ctest combo_guard).
- DFI with km_opt = 5 (SMS-3DTKE), swint_opt = 1, aer_opt = 1 or icloud 2 / 3 is refused by the model and the
  translator (no WRF DFI reference); the translator refuses DFI with the ocean models and km_opt = 5 with the
  adaptive time step, as the model does (ctest combo_guard, translator tests).
- The 3-D PWP ocean with Noah-MP is refused by the model and the translator (the PWP cases run Noah); BEP with BouLac
  is refused by the FP32 build (no real\*4 reference; ctests combo_guard, fp32_guard).
- The UCM reads the NUDAPT building height from the wrfinput variable BUILD_HEIGHT (the wrfinput name of HGT_URB2D),
  so NUDAPT morphology input is refused as documented; it read HGT_URB2D, which no wrfinput holds, and ran such inputs
  with the table morphology (ctest urban_input_guard). Inputs without BUILD_HEIGHT are unchanged.
- Nested runs: a domain's copy of run.tiles counts as read (no 'unaccessed config key' warning per domain).
- Tests: tile_nest_stress fails a run without its 2 x 2 tile threads and starts only as many runs as the memory holds;
  tools/ci/ci_submit.sh --diff-jobs (default 4) and --ci-ref.
- Documentation: README no longer says the FP32 builds refuse every option without a WRF real\*4 reference (they
  refuse some; the others run unchecked, docs/FP32_IDENTITY.md lists what is checked); STATUS: P3 on nests in FP32 is
  mp_physics 50 only, pxlsm_smois_init 0 is checked in the column driver only, Shin-Hong tiles are FP64 only.

### Changed
- CUDA FP64 and CUDA FP32 identity builds: Kain-Fritsch (cu_physics = 1) runs on a second stream of the thread beside
  the surface layer, land surface and PBL schemes when they read none of its outputs (the revised MM5 surface layer,
  the slab or Noah LSM, YSU, no gravity wave drag, no urban, lake or ocean model; one patch, inside a time step;
  CPPWRF_CU_OVERLAP=0: one stream; not in the fast CUDA FP32 build). WSM6's stage forms (CPU FP64, CUDA FP64 and CUDA
  FP32 identity builds) compute n0sfac, eacrs and the ice fall speed where they are read, so clear-air points skip
  them. The outputs are unchanged (wrfout byte-identical with and without the overlap); on the G4 (RTX PRO 6000
  Blackwell, sm_120) four cases with Kain-Fritsch and WSM6 stepped 1.036-1.061 times as fast with both changes
  (1.028-1.057 from the overlap alone; median step time before / after, 1 h with history off, CUDA FP64 and FP32
  identity builds; a case without Kain-Fritsch 1.000).

## 1.7.3 (2026-12-03)

### Added
- Moving nests with WRF's CONUS and tropical physics suites: phy_init of a moved nest's new points (start_em with
  grid%moved) for Thompson (mp_physics 8), Tiedtke and New Tiedtke (cu_physics 6, 16), MYJ / Eta (bl_pbl_physics 2,
  sf_sfclay_physics 2: myjsfcinit, myjpblinit, U10E / V10E) in addition to WSM6, Kain-Fritsch, YSU, revised MM5,
  Noah and RRTMG; gwd_opt on domain 1 (not on the moving nest). Suite cases MNC (MV1's four moves of d02 on N3 with the CONUS suite, gwd_opt 1 on d01) and MNT
  (the tropical suite), 3 parent steps and 1 h on both domains, in CPU and CUDA FP64 against WRF dmpar with one MPI
  rank built with preset moves, -r8 -fdefault-double-8 (wrfref flavor r8d8dmmove; data movephys_data.tar). FP64 only:
  the FP32 build refuses Thompson, Tiedtke, New Tiedtke and MYJ / Eta on a moving nest (no real\*4 reference), the
  translator warns.
- The adaptive time step (use_adaptive_time_step) on two-way nests with adaptation_domain = 1 (dyn_em/adapt_timestep_em.F's
  nest branch: the nest adapts at its first step of each parent step and rounds its step down to one that divides its
  parent's evenly, CEILING(parent%dt / dt); its lbc_fcx_gcx weights stay those of its start, at its first step's dt;
  the physics run by their activation times on every step, as first_rk_step_part1 takes
  use_adaptive_time_step rather than solve_em's adapt_step_flag), per-domain target_cfl, target_hcfl, max_step_increase_pct and
  starting / max / min_time_step (translator: [d0N] time_<key>, the nest's history interval [d0N]
  time_history_interval_s): suite cases ADN3 and ADN3B (3 minutes and 1 h, both domains) and ADN3R (restarted at 30
  min from its own wrfrst files against WRF's run resumed there, the wrfrst files against WRF's) in CPU and CUDA
  FP64 against WRF -r8, ADN3 (3 minutes and 1 h) in CPU FP32 against WRF real\*4 and CUDA FP32 identity (wrfref tag
  adtn, data adtn_data.tar); the files test
  adn3 (wrfrst every minute, resumed from WRF's file at minute 1). Refused: adaptation_domain > 1 (the parent's step
  from the nest's), more than two domains, one-way nests, a decomposed run, use_adaptive_time_step differing between
  domains.
- Nests initialised from their wrfinput through input stream 2 (`fine_input_stream = 2` with `io_form_auxinput2 = 2`,
  `[d0N] fine_input_stream = 2`): the nest reads only the Registry i2 fields of its wrfinput (terrain, map factors,
  land use, soil and surface fields, the vertical coordinate) and takes its wind, theta, geopotential, dry-air mass,
  moisture and the 2-m / 10-m diagnostics from the parent's interpolation, as WRF's med_nest_initial does. Suite case
  FIS3 (N3 with the nest through stream 2: 3 parent steps and 1 h) in CPU FP64, CUDA FP64, CPU FP32 against WRF
  real\*4 and CUDA FP32 identity, and FIS3 restarted at 30 min (1 h, against WRF's own resumed run) in CPU FP64
  (data fis_data.tar). The
  translator accepts `fine_input_stream` 0 and 2 per domain and `io_form_auxinput2 = 2`, and stops as wrf.exe does on
  `fine_input_stream /= 0` without `io_form_auxinput2`. Not supported (refused): moving nests, decomposed runs, the
  UCM, the lake model, land surface models other than the slab and Noah, the MYNN PBL, the aerosol-aware Thompson,
  Ferrier-Aligo, the ocean mixed layer, the adaptive time step (model and translator; tests/verify/nest_guard_test.py).
- Ferrier-Aligo microphysics (mp_physics 5) on two-way nests (max_dom = 2) in FP64, identical to WRF 4.8.0 -r8: fer_hires_init's
  CBFR (DTPH) is a module value in WRF, so every domain uses the time step of the domain initialised last (the
  parent on a fresh start, mediation_integrate.F's start_domain calls; the nest on a restart); WRF's RHgrd_out on
  domain 1 only (each domain now passes its own grid id to the physics; before, every nest ran as domain 1); on a
  fresh start, start_domain(parent) after the nest's initial feedback resets the parent's F_ICE_PHY / F_RAIN_PHY /
  F_RIMEF_PHY to 0 / 0 / 1 as fer_hires_init does. The Goddard 4-ice refusal on nests, which the missing grid id
  had bypassed, now applies. Suite cases FEN3 (N3 with Ferrier-Aligo on both domains: 3 parent steps and 1 h) and FEN3R (restarted
  at 30 min, against WRF's run resumed from its own wrfrst files at 30 min), each with a CUDA FP64 twin.
- Ferrier-Aligo in the FP32 build, identical to WRF 4.8.0 real\*4: fer_hires_init's PARAMETERs folded in REAL as
  gfortran folds them, CONDENSE / DEPOSIT in REAL(8) as WRF, the GPVS table, the MAX of Q_col's operand order of
  WRF's r4 object. Column driver tests/phys/mp_fer runs the FP32 driver against WRF's real\*4 object when WRF_R4_DIR
  is set. Suite cases FER1 (3 minutes, 1 h, restarted at 30 min), FEN3 and FEN3R in CPU FP32 against WRF real\*4 (data
  fern_data.tar), each also a CUDA FP32 identity case. Ferrier-Aligo with more than one nest (max_dom > 2) stays
  refused (model and translator).
- The 1-D ocean mixed layer (sf_ocean_physics = 1, phys/module_sf_oml.F; Pollard, Rhines and Thompson 1973):
  omlinit (oml_hml0 > 0, 0 and < 0) and OML1D at the water points after the land surface model (TML, T0ML, HML,
  H0ML, HUML, HVML, TMOML; TSK = TML), oml_gamma and oml_relaxation_time, with the revised MM5 surface layer
  (isftcflx 0-2) and Noah or Noah-MP; restart fields; tiles (OML1 and OMLN3 2 x 2, OMLV 3 x 1; MPI ranks share the
  patch code and are not run in the suite); two-way nests with oml_hml0 > 0 (omlinit on
  the nest and again on the parent after the initial feedback, the OML fields fed back). The model checks the
  wrfinput's SF_OCEAN_PHYSICS attribute as WRF does. Suite cases OML1, OML2, OML3, OML4 (P4), OMLV (V1, Bay of
  Bengal, isftcflx 1), OMLNM (Noah-MP), OMLN3 (two-way nest), restart_oml1 and OML1 restarted at 30 min in CPU FP64
  against WRF -r8 (3 minutes and 1 h), with CUDA FP64 twins of the 1 h, restarted and tiled cases; OML1 (3 minutes, 1 h and restarted) in CPU FP32 against WRF real\*4 and CUDA FP32 identity
  (wrfref tags ocean1 / ocean2; data ocean_data.tar). The translator passes sf_ocean_physics = 1 and the oml_\*
  options on and stops on omlcall as WRF does.
- Not ported: the 3-D PWP ocean (sf_ocean_physics = 2); the ocean mixed layer with other surface layers or land
  surface models, the lake model, sst_update, sst_skin, the adaptive time step, moving nests, on nests with
  oml_hml0 <= 0, on nests with Ferrier-Aligo (mp_physics 5) and on nests in FP32.
- Lightning diagnostics (lightning_option 1, 2, 3, 11; WRF 4.8.0 module_lightning_driver.F): the CRM Price and Rind
  1992 flash rates from the maximum vertical velocity (1) and from the reflectivity cloud top of REFL_10CM (2), the
  lightning potential index LPI (3) and the CPM flash rate from the Grell-3D cloud top KTOP_DEEP (11), with the IC:CG
  partitions iccg_method 0 and 2 (1 is refused: WRF -r8 stops in lightning_driver, an 80-character message), flashrate_factor, lightning_dt and lightning_start_seconds; IC_FLASHCOUNT,
  CG_FLASHCOUNT and LPI in the history, the flash rates and LTNGACTTIME in wrfrst. Suite cases LTN1, LTN1B, LTN2
  (restarted at 30 min), LTN3, LTN11 in CPU FP64 against WRF -r8 / -r8d8 (data sevdiag_data.tar, sevdiag2_data.tar),
  CUDA FP64 twins of the 1 h cases (LTN2's restart in CPU FP64 only).
  One domain, one patch, fixed time step, FP64; the translator writes [phys] lightning_option and its settings.
- The multi-layer urban canopy model BEP (sf_urban_physics = 2, module_sf_bep.F) with the Noah LSM and the YSU PBL
  on one domain: urban_param_init's street and building-height entries of URBPARM.TBL, urban_var_init's BEP state
  (TRB_URB4D, TW1_URB4D, TW2_URB4D, TGB_URB4D, SFW1_URB3D, SFW2_URB3D, SFR_URB3D, SFG_URB3D, TSK_RURAL), lsm's BEP
  block (SUBROUTINE BEP at the urban points, the source terms weighted by the urban fraction with the rural fluxes,
  the grid-cell fluxes, skin temperature, emissivity, albedo and UST), seaice_noah's level-1 terms, YSU's BEP source
  terms (bepswitch = 1) and the surface driver's 2 m / 10 m values at the urban points. Suite case BP4 (P4 with BEP,
  3 minutes and 1 h) in CPU FP64 against WRF real\*8 and in CPU FP32 against WRF real\*4 (wrfref tag
  bep-20261202T2251Z; data bep_data.tar), with CUDA FP64 and FP32 identity twins; column test tests/phys/sf_bep and
  the BEP variant of tests/phys/suite (SUITE_URBAN=2). The translator translates sf_urban_physics = 2 with Noah and
  YSU on one domain. BEP with MYJ (myjurb) or BouLac, on nests, with the adaptive time step, use_wudapt_lcz = 1,
  NUDAPT morphology or a restart, and BEP+BEM (sf_urban_physics = 3) stay unsupported (refused by the model and the translator).

### Fixed
- A nested run of zero length (run.run_time = 0) crashed in med_nest_initial, which read the time integration a
  zero-step model does not build; it now ends after initialisation as WRF's does (nest_guard: in one patch and with
  run.tiles 2x1).
- Tests: a segmented adaptive WRF reference keeps each part's own history files (tools/gcp/wrf_ref_run.py), so the
  restarted adaptive nest case ADN3R compares DT at tolerance 0 on the resumed leg too; the harness exception for
  that leg's DT is removed (adtn_data.tar rebuilt, wrfref tag refsplice-20261203T124121Z).
- Tests: the CUDA FP64 case real_kesskf_r8_fp64_cuda_t3x1 also fetches suite_data.tar, whose run_P4_r8/steps inputs
  it reads (it passed before only when that archive was staged for another case). nest_guard's deep_dt checks expect
  both builds to pass the nest time step checks (since 1.7.2 the FP32 build runs nests of nests with WRF
  real\*4's time step) and no longer depend on a domain-3 input file.

## 1.7.2 (2026-12-03)

### Added
- FP32 identity on nests of nests whose time step WRF real\*4 iterates: WRF divides a nest's REAL grid%dt from its
  parent's REAL grid%dt (set_timekeeping.F) while its clock steps by the exact fraction, so with d01 dt 20 s and
  ratios 3, 3 d03's grid%dt is real(real(20 / 3) / 3), one ulp from real(20 / 9). The FP32 build now runs such a
  nest's model with WRF's grid%dt and keeps the exact step for the clock, alarms and step counts; it refused these
  nests before (unless `allow_unverified`). Suite case N3T20 (N3T with d01 dt 20 s: 3 d01 steps, 30 min, and N3T20R
  restarted at 15 min, its wrfrst identical to WRF's) in CPU FP32 against WRF real\*4 and in CPU FP64 against WRF -r8
  (wrfref flavors r4 / r8; data fp32nb_data.tar), each also a CUDA FP32 identity or CUDA FP64 case. FP64 results and
  every other configuration are unchanged (the FP64 build already ran WRF -r8's iterated double dt).
- Restarts with the single-layer UCM (sf_urban_physics = 1, URBPARM.TBL) on one domain and on two-way nests: the UCM
  state is in CPPWRF's restart files and read from WRF's wrfrst files, and a run resumed from a wrfrst file goes
  through phy_init's urban_var_init with restart = .true. as wrf.exe (QC_URB2D = 0.01, SH / LH / G / RN_URB2D = 0,
  UTYPE_URB2D and FRC_URB2D again), so it matches WRF's resumed run, not the uninterrupted one. Suite cases U4R and
  UCN3R (restarted at 30 min, the wrfrst files identical to WRF's but FLXHUMVG_URB and FLXHUMT_URB, uninitialised locals in WRF)
  in CPU FP64 and FP32 against WRF 4.8.0 r8 / r4 run in two parts (wrfref run.segment; data ucmrst_data.tar), and U4
  resumed from CPPWRF's own restart file against the uninterrupted run, each also a CUDA FP64 and a CUDA FP32 identity
  case. Restarts with use_wudapt_lcz = 1 stay refused (model and translator).
- Implicit-explicit vertical advection (IEVA, &dynamics zadvect_implicit = 1; WRF 4.8.0 dyn_em/module_ieva_em.F):
  WW_SPLIT, CALC_MUT_NEW and advect_{u,v,s,ph,w}_implicit on the last RK stage of rk_tendency and rk_scalar_tend,
  advect_scalar_mono's ieva_corr, and w_damp's threshold w_crit_cfl (WRF's W_DAMP with zadvect_implicit > 0);
  WW_SPLIT's REAL(KIND=4) locals and the REAL(KIND=8) tridiagonal systems as WRF's objects compute them in both
  precisions (unit test test_ieva against WRF's module_ieva_em.o of the real\*4 and -r8 builds). CPU and CUDA kernels.
  One real-data domain without nests, run as one patch (tiles / MPI ranks and nests are refused). Suite cases IEV (the
  physics of WRF's namelist.input.IEVA.4km, dt 180 s on 15 km; against WRF -r8 -fdefault-double-8) and IEVK (P4
  physics) in CPU FP64 and FP32 (against WRF real\*4), each also a CUDA FP64 and a CUDA FP32 identity case; IEVR (IEV
  restarted at 30 min) and the drop-in wrf.exe on IEV in CPU FP64; data ieva_data.tar, ieva2_data.tar. The
  translator passes zadvect_implicit on (WRF's "Time step too large" check with reasonable_time_step_ratio stays).
- Digital filter initialisation (WRF's `&dfi_control`: dfi_opt = 2 DDFI, 3 TDFI; share/dfi.F, wrf_dfi,
  set_timekeeping's stage clocks): the backward integration (adiabatic, qv only, a negative time step, boundaries
  extrapolated back), the filtered forward integration with the physics, the filter weights of dfi_nfilter 0-7
  (bit-identical to WRF's Fortran in FP64 and FP32: tests/unit/test_dfi_weights.cpp), dfi_array_reset (the surface
  fields' restore) and each stage's start_domain (start_em's state, phy_init again), the forecast from the filtered
  state. DFL (dfi_opt = 1) is refused (its forecast's late start with WRF's clock and output quirks is not ported).
  One domain, one process, the
  physics phy_init runs again for (mp_physics 0 / 6, cu_physics 0 / 1, bl_pbl_physics 0 / 1, sf_sfclay_physics 0 / 1,
  sf_surface_physics 0 / 2, RRTMG), FP64 only (the FP32 build refuses dfi.opt: its filtered state is not identical
  to WRF real\*4's; ctest fp32_guard). wrfrst carries WRF's DFI restart fields (the forward stage's accumulations,
  the saved surface fields, DFI_RH; the DFI_Q* fields read back on a restart and written again). Suite cases DFI3,
  DFI2 (1 h, CPU and CUDA FP64 against WRF -r8) and DFI3R (restarted at 30 min); data dfi_data.tar.
- bl_pbl_physics per domain: a nest's value is domain 1's or 0 (check_a_mundo), so a PBL parent runs LES nests
  without a PBL scheme as WRF's test/em_real/namelist.input.pbl-les (bl_pbl_physics = 1, 0, 0, diff_opt 2, km_opt 4,
  3, 3): the nest mixes vertically through diff_opt 2 with its own km_opt (3-D Smagorinsky or 1.5-order TKE). Suite
  cases PLK2N3 (N3 with YSU on d01 and no PBL on d02, km_opt 4, 2; 3 parent steps, 1 h, restarted at 30 min), PLN3
  (km_opt 4, 3; 3 parent steps: WRF blows up later on the 5 km nest), PLT3 (three domains, 1, 0, 0, km_opt 4, 2, 2;
  3 parent steps, 1 h, restarted at 30 min), PLT3S (km_opt 4, 3, 3, WRF's layout) and PLT3B (1, 1, 0, km_opt 4, 4,
  3), 3 parent steps (WRF blows up later with km_opt 3 on these nests), against WRF 4.8.0 -r8 (wrfref; data
  pblles_data.tar), CUDA FP64 twins, PLK2N3 and PLN3 in FP32 against WRF real\*4 (each also a CUDA FP32 identity case). Refused (model and translator): another nest value than
  domain 1's or 0, 0 under MYNN / EEPS (wrf.exe stops), 0 with MYJSFC (sf_sfclay_physics 2 reads TKE_PBL, which WRF
  does not allocate without the MYJ / BouLac PBL), an LES moving nest.
- nwp_diagnostics = 1 with the Thompson microphysics (mp_physics 8 / 28): calc_refl10cm computes the lowest level only
  between the history steps (solve_em's ke_diag = kms), as WRF's REFD_MAX reads it (suite case NWPT, restarted at
  30 min: NWPTR).
- nwp_diagnostics = 1 in decomposed runs (run.tiles, run.ranks): cal_helicity exchanges HALO_EM_HELICITY's fields
  and the patches' UH before the smoothing; each patch copies the edge points it owns.
- p_lev_diags / z_lev_diags: WRF's P_PL ... / Z_ZL ... fields are kept between their computations (start_em's pld /
  zld, diagnostics_driver's at the end of the solve every interval) and written by the auxhist23 / auxhist22 frames.
  Now on two-way nests (each domain's auxhistN_interval, the parent's fields before the nest's feedback, a nest's
  t = 0 frame from its state before the first med_nest_force; not on moving nests, not with an interval of one time
  step) and in resumed single-domain runs at a multiple of the interval (wrfrst / restart files carry P_HYD /
  P_HYD_W). Suite cases PLZ, PLZR (restarted at 30 min), DGN3 / DGN3Z (N3 with nwp_diagnostics and p_lev_diags /
  also z_lev_diags on both domains).
- FP32: p_lev_diags / z_lev_diags against WRF real\*4 (PLZ FP32). nwp_diagnostics stays FP64 only (REFL_10CM /
  REFD_MAX differ from WRF real\*4 in the last bits).
- Stochastic physics (&stoch, WRF 4.8.0's dyn_em/module_stoch.F) on a single real-data domain: SKEBS (skebs = 1,
  skebs_vertstruc 0 / 1), SPPT (sppt = 1), the random perturbation field (rand_perturb = 1) and the SPP patterns
  (spp = 1, spp_conv / spp_pbl / spp_lsm), with nens and the seeds, as WRF's real\*4 build computes them: the spectral
  AR(1) patterns with gfortran's random numbers (libgfortran's xoshiro256\*\*), FFTPACK5's complex backward transforms
  (cfft1i / cfft1b, generated from WRF's FFTPACK5 by tools/fftpack5_to_cpp.py) and the tendency perturbations of
  UPDATE_STOCH_TEN and perturb_physics_tend. The patterns, spectral coefficients and seeds are in wrfout and wrfrst as
  WRF writes them, and a run resumes from WRF's wrfrst files. Unit test test_stoch against WRF's own module_stoch and
  FFTPACK5 objects (tests/phys/stoch/oracle.F90); suite cases STK, STKV, STP, STR, SPP, STA, STAR (restart) and a
  drop-in case in CPU FP32 against WRF real\*4 (each also a CUDA FP32 identity case; data stoch_data.tar). FP32 builds
  only: WRF's -r8 build passes 8-byte REAL / 16-byte COMPLEX arrays to FFTPACK5's real(kind=4) routines, so it has
  no valid patterns; the FP64 build refuses &stoch. Not ported: nests, tiles / MPI ranks, the adaptive time step,
  multi_perturb, perturb_bdy, perturb_chem_bdy, and the SPP consumers (spp_pbl with MYNN or gwd_opt = 3, spp_lsm
  with RUC are refused). The translator passes &stoch on.

### Fixed
- Tiled runs with nests (`tiles` > 1): a check added in this release read the shared configuration from every tile
  thread before the nest driver's serial section, which could crash or hang about 5 % of such runs (results of runs
  that finished were unaffected). The check runs inside the serial section again and the configuration records its
  keys read under its own lock; new tests run concurrent readers and a tiled-nest stress loop.
- A nest started from its own wrfinput file now blends and adjusts from the base state WRF's start_domain recomputes
  from the nest's terrain (mub, phb, pb, alb; mub_save of adjust_tempqv), not from the file's MUB, PHB, PB and ALB.
  Both agree when real.exe ran in the model's precision; with other inputs (N3T20's real\*8 inputs rounded to float for
  the FP32 build) the file's values put THM, QVAPOR and P of the parent off WRF's from t = 0 inside the nest's
  footprint.
- The translator accepts the inactive `&dfi_control` keys of dfi_opt = 0 (and on a restart) and the inactive
  `&diags` keys of p_lev_diags / z_lev_diags = 0 as notices: WRF's test/em_real namelist.input.jan00, ndown_1 and
  ndown_3 translate without errors.
- km_opt 2: bound_tke as WRF's object code (maxps / maxss with the zero second: a -0 TKE becomes +0, then minps /
  minss with tke_upper_bound); CPPWRF kept a -0 TKE (WRF real\*4's wrfrst TKE_2 of PLK2N3R had +0 at 2 points).
- FP32 build, km_opt 3 (smag_km): the deformation's square root follows WRF real\*4's object code, sqrtps for the
  groups of four i iterations and powf for the remaining ones (the predicate was the FP64 build's two-lane one).

## 1.7.1 (2026-12-02)

### Added
- FP32 identity with WRF 4.8.0 real\*4 for the CLM lake model (sf_lake_physics = 1) and the single-layer UCM
  (sf_urban_physics = 1), on one domain and on two-way nests: suite cases LK1 (3 minutes, 1 h and restarted at 30
  min, its wrfrst identical to WRF's), U4 (3 minutes and 1 h), LKN3, LKN3R (restarted at 30 min), LKN3M and UCN3 (3
  parent steps and 1 h) in CPU FP32 against WRF real\*4 (wrfref flavor r4; data v17fp32lu_data.tar), each also a CUDA
  FP32 identity case. The FP32 build no longer refuses the lake model and the UCM on nests; the translator no longer
  warns that they match in FP64 only. Restarts with the UCM and the UCM with use_wudapt_lcz = 1 on nests stay
  unsupported. On nests the FP32 build runs the lake model with the Noah LSM only (the cases above).

### Fixed
- Moving nests with the lake model are refused (by the model and the translator): lakeini on the points a move
  uncovers (bl_init) is not ported.
- Nests whose INI configuration gives a domain another sf_urban_physics are refused (WRF runs one value on every
  domain).
- wrfout / wrfrst: without sf_urban_physics in namelist.input, the model's value now selects the UCM fields
  (TRL_URB, TBL_URB, TGL_URB and the others fed back from a nest) and SF_URBAN_PHYSICS.
- tests/verify/vm_data.txt lists v17fp32s_data.tar and v17fp32lu_data.tar (the full-suite data lists missed them).
- Goddard 4-ice (mp_physics 7): a cloudy point whose land mask XLAND is neither 1 nor 2 stops the run with WRF's
  ' xland is not 1. or 2., run stopped' (a fatal code checked after the kernel) instead of carrying NaN radii on.
- Goddard 4-ice: the operand WRF's object code returns on a signed-zero tie in praci, dhacr, PSSUB / PGSUB / PHSUB,
  the amax1 / amin1 of pint in the deposition budget, phfr, pint = min(pint + pidep, dep) and ern (the final RTL of
  the -r8 build: the register allocator put the zero literal in the destination of maxsd / minsd at the first
  sites); tools/maxlit.py --bad accepts a line marked "maxlit: keep".
- LSMINIT's SNOALB = MAXALB(IVGTYP) without rdmaxalb refuses an IVGTYP outside WRF's 50-entry MAXALB table (the
  MODIS LCZ categories 51 to 61, LU_INDEX 0) instead of reading outside the table.
- Refused (model and translator) as not proven against WRF: Ferrier-Aligo (mp_physics 5) with ACM2, Goddard 4-ice
  with MYNN or ACM2; the translator no longer claims WRF stops for those pairs, and scalar_pblmix = 1 with Goddard
  4-ice (no 4-D scalars) is a notice, not an error.
- MIN / MAX with a literal or PARAMETER constant: the operand WRF's object code returns on a signed-zero tie and on a
  NaN, site by site, from the final RTL of WRF 4.8.0's r4, r8 and r8d8 builds (gfortran 14.2 -O2 -ftree-vectorize
  -funroll-loops): the register allocator decides which operand of the commutative maxsd / minsd is second, so "the
  constant wins" held at most but not all zero sites. About 470 calls in 43 files take WRF's operand order
  (c_max_r4first / c_min_r4first where the real\*4 and real\*8 builds differ). New oracles
  tools/data/varmaxc_{r4,r8,r8d8}.json.gz, `tools/varmax.py const` and the ctest varmax_const.
- MIN / MAX of two variables: the oracle now reads the packed and if-converted min / max of vectorised loops
  (UNSPEC_IEEE_MAX / MIN, operand 2 per lane), traces each operand through reloads and spills, and covers the cumulus,
  PBL, surface, microphysics and radiation driver modules; the oracle build now defines EM_CORE = 1 as WRF's compile
  does (it took the #else branch of 25 files before; all 288 optimised oracle objects are code-identical to WRF's build;
  the 5 -O0 I/O files are excluded). About 340 two-variable calls in 35 files are rewritten to WRF's operand (NSSL,
  MYNN, Noah-MP, WSM6, Lin, RUC, New Tiedtke, Thompson, Ferrier, WDM6, YSU, Tiedtke, obs nudging and others); values
  change only on a signed-zero tie or a NaN.
- New Tiedtke (cu_physics 16): every MIN / MAX was glibc's fmax / fmin, which ignores a NaN operand; they now return
  the operand WRF's maxsd / minsd returns on a NaN or a tie (c_max / c_min, integer-domain selections on the device),
  with the operand order the oracles decide (the shallow and deep passes of the shared parcel step each with their
  own). Finite non-tie values are unchanged. Unit test test_ntiedtke_minmax (cuadjtqn with NaN and signed-zero
  inputs, double and float, host and device).
- MIN / MAX tie side, review of the two entries above: c_max_r4first / c_min_r4first follow the build's precision,
  not the operands' type (a DOUBLE PRECISION operand of the real\*4 WRF is a double in the FP32 build; unit test
  test_minmax_r4first); NSSL and P3 are checked against the r8d8 oracles their references come from; tools/varmax.py
  no longer matches a C++ call to an alike Fortran call by a loose name (qcw for qcw1), a kind suffix
  (0.04_kind_phys), a shared loop index, an alike call without a MIN / MAX node, or a neighbour that does not bound it
  on both sides; NSSL's calls are matched within the statement their `// <line>` tag names, and
  `varmax: F90 [<file>:]<line>` pins the Fortran statement of a C++ path read by eye. About 90 calls take the
  corrected operand (NSSL, YSU, MYNN surface layer, WSM5 / WSM3 / WDM5 / WDM6 / WSM6 n0sfac, Thompson tables, Noah-MP
  and others; WDM's shared snow slope takes slope_snow's or slope_wdm6's operand by caller); values change only on a
  signed-zero tie or a NaN. test_ntiedtke_minmax compares host and device bit for bit where the operands pass
  through.

### Changed
- GPU performance, the same operations on the same values (CUDA FP64 and CUDA FP32 identity builds; CPU builds and the
  fast CUDA FP32 build run the code before): YSU's column kernel keeps 11 column arrays instead of 28 (compute_lean:
  recomputed heights and layer terms, in-place tridiagonal solves keeping the pivots, qc / qi reusing the qv
  factorization; stack per thread with nvcc 12.4 for sm_75 at 48 levels 4240 -> 2128 B in FP32 identity, 8464 -> 4240 B
  in FP64), and WSM6's sedimentation stages return early on columns whose rain and snow + graupel sums are zero, without
  the dead loads and the 2nd-order fall speeds the 3rd order overwrites. CPPWRF_YSU_LEAN=0 / CPPWRF_WSM6_LEAN=0 select
  the kernels before. Unit tests test_ysu_lean and test_wsm6_lean compare both forms bit for bit (test_ysu_lean is
  skipped in the fast FP32 GPU build, which never runs the lean kernel). Timing on a Colab G4 (RTX PRO 6000 Blackwell,
  sm_120, driver 580.82.07) at the pre-merge commit 4274b74d, binaries built with nvcc 12.4 for sm_75 (PTX JIT-compiled
  by the driver; the release's nvcc 13.1 sm_120 build was not timed), the same binary run with CPPWRF_YSU_LEAN=0
  CPPWRF_WSM6_LEAN=0 and with the defaults, 1 h with history off, median of 2 runs per form (3 for M15 in FP32
  identity): the step time fell by 1.3 - 3.0 % in M15, L15 (P4 physics with radt 15 on larger 15 km domains) and P4 in
  FP32 identity and in M15 and P4 in FP64; the control D0 (Thompson, MYJ, Tiedtke; one run per form) changed by about
  0.1 %. Per-kernel timing (CPPWRF_KTIME=1, one M15 run per form): YSU 22 % faster in FP32 identity, 13 % in FP64. 1 h
  wrfout files (history every 10 min) were byte-identical between the two forms for M15, P4 (both builds) and D0; L15
  was timed only.

## 1.7.0 (2026-12-01)

### Added
- The Goddard 4-ice microphysics (mp_physics = 7, NUWRF4ICESCHEME, module_mp_gsfcgce_4ice_nuwrf.F), CPU FP64,
  identical to WRF 4.8.0 -r8: fall_flux's sub-stepped sedimentation of rain, snow, graupel, hail and cloud ice,
  saticel_s (the 4-ice processes, Tao's saturation adjustment new_ice_sat 9, the latent heating budget, the effective
  radii and the inline 10 cm reflectivity), sgmap, vqrqi, consat_s's constants with libmvec's vector pow in its k loop
  and saticel_s's chunks of 16 columns (the lanes from the tile's first column, as WRF's vectorised loop),
  gamma_toshi's REAL\*16 arithmetic of the -r8 build (binary128, as libgcc's soft-float routines) for the cloud
  effective radius over land and water; HAILNC / HAILNCV, RE_*_GSFC, PHYS_TOT and ACPHYS\* in the history, wrfrst and
  native restart files; radiation_driver's RE_CLOUD / RE_ICE / RE_SNOW = RE_*_GSFC * 1e-6 before RRTMG (use_mp_re 1:
  RRTMG reads them; 0 at the first step as WRF); do_radar_ref 1 (REFL_10CM at the history steps). Column driver
  tests/phys/mp_gsfcgce (gsfcgce_4ice_nuwrf against WRF's object bit for bit: tiles of 1 to 47 columns, dt 10-120 s,
  dx 1-30 km, land and water, the first and later steps, the radar reflectivity), suite cases GOD1 (P4 with Goddard)
  and GODR (no cumulus, use_mp_re 0, do_radar_ref 1), 3 steps, 1 h and restarted at 30 min (GOD1 also as 2 x 2
  tiles), GODV (V3: 3 km, Noah-MP, snow, graupel and hail at the ground), 3 steps, 30 min and restarted at 15 min, the restart checks restart_god1 / restart_godr, CUDA FP64 twins (tests/verify/refs/god_refs.txt: real.exe
  on P4's met_em files). Refused (model and translator): nests, FP32 (no real\*4 reference), the adaptive time step,
  nwp_diagnostics, radiation other than RRTMG LW and SW, swint_opt 2, the ideal cases, runs without the column
  physics; the WRF-Chem coupling (gsfcgce_gocart_coupling) and the legacy 3-ice scheme (mp_physics 97) are not ported.
- FP32 two-way nests with Lin (mp_physics 2), WDM6 / WDM5 (16 / 14), the aerosol-aware Thompson (28) and Noah-MP
  (sf_surface_physics 4, opt_crop = opt_irr = 0), CPU FP32 bit-identical to WRF 4.8.0 real\*4 on both domains, the
  restart included (suite cases LINN3, LINN3R, D6N3, D6N3R, D5N3, TAN3, TAN3R, NMPN3, NMPN3R in FP32, 3 parent steps
  and 1 h, the restarted ones also against WRF's wrfrst files at 30 min; data v17fp32n_data.tar; each also a CUDA FP32
  identity case). The FP32 build no longer refuses these on nests; it still refuses Noah-MP nests with crops or
  irrigation, and the lake model, the UCM and the terrain options on nests (no real\*4 reference).
- The Pleim-Xiu land surface model (sf_surface_physics = 7, module_sf_pxlsm.F with its land-use tables
  module_sf_pxlsm_data.F, 2 soil layers through Noah's LSMINIT), CPU FP64, identical to WRF 4.8.0 -r8, with the
  Pleim-Xiu surface layer and ACM2: VEGELAND's land-use weighting (libmvec's vector log as in WRF's build), SOILPROP,
  PXSNOW, SURFPX with its LSM sub-steps and QFLUX; pxlsm_smois_init 0 / 1, pxlsm_modis_veg 0 / 1; MODIS, USGS,
  USGS28, NLCD40 and NLCD50 tables; the inputs LANDUSEF, SOILCBOT, IMPERV and CANFRA from WRF's real.exe; restart.
  Column driver tests/phys/lsm_px (every land-use set against WRF's pxlsm bit for bit), suite cases PX1, PX1M (3
  steps, 1 h, restarted at 30 min; 1 h as 2 x 2 tiles) and the restart check restart_px1 on real.exe's PX input from P4's met_em files
  (IMPERV / CANFRA added: tests/verify/refs/px_prep.sh), CUDA FP64 twins. Refused (model and translator): the soil
  nudging (pxlsm_soil_nudge = 1), nests, FP32 (no real\*4 reference), fractional_seaice, sst_update, sst_skin, tmn_update,
  urban and lake physics, surface layers and PBL schemes other than Pleim-Xiu and ACM2, cppwrf_real input.
- The Ferrier-Aligo microphysics (mp_physics = 5, FER_MP_HIRES, module_mp_fer_hires.F), CPU FP64, identical to WRF
  4.8.0 -r8: FER_HIRES, EGCP01DRV and EGCP01COLUMN with the Asai condensation and deposition (CONDENSE, DEPOSIT, at
  most 10 iterations as WRF), fer_hires_init's lookup tables from ETAMPNEW_DATA.expanded_rain (REAL\*4 or WRF's _DBL
  file: the same values) and GPVS's saturation tables, MY_GROWTH_RATES and the time-step constants at every call, the
  domain-1 RHgrd above 850 hPa; the advected total condensate QT (CWM), F_ICE_PHY / F_RAIN_PHY / F_RIMEF_PHY in the
  history, wrfrst and native restart files, SR to the land surface, cal_cldfra1's FER_MP_HIRES branch for the
  radiation. Column driver tests/phys/mp_fer (fer_hires_init and FER_HIRES against WRF's object bit for bit), suite
  cases FER1 (P4 with Ferrier-Aligo) and FERN (NAM-like: with BMJ, MYJ, the Eta surface layer, Noah, RRTMG), 3 steps,
  1 h and restarted at 30 min (FER1 also as 2 x 2 tiles), the restart checks restart_fer1 / restart_fern, CUDA FP64
  twins (tests/verify/refs/fer_refs.txt: real.exe on P4's met_em files, WRF's _DBL table). Refused (model and
  translator): nests, FP32 (no real\*4 reference), the adaptive time step, do_radar_ref 1 / nwp_diagnostics, RRTMG with
  icloud = 0, the ideal cases; mp_physics 15 (FER_HIRES_ADVECT) and 95 (the old Eta Ferrier) stay unsupported.
- FP32 identity with WRF 4.8.0 real\*4 for the RUC LSM (sf_surface_physics 3), NSSL 2-moment (mp_physics 18 / 17) and P3
  (50 / 51), on one domain (suite cases RUC4, N18, P3MP: 3 minutes, 1 h and restarted at 30 min) and on two-way nests
  (RUCN3, NSN3, P3N3 and their restarted variants; data v17fp32s_data.tar; each also a CUDA FP32 identity case). The
  FP32 build no longer refuses RUC, NSSL and P3 on nests; the translator no longer warns that they match in FP64
  only. RUC4's restarted case waives TSNAV in the wrfrst comparison: WRF's RUC reads the uninitialised local ILNB
  there (its other variables and the whole history are identical).
- Column tests: tests/phys/mp_p3 and tests/phys/mp_nssl also run WRF real\*4 against the float kernels when
  WRF_R4_DIR is set.

### Fixed
- FP32 build, P3: cons3 / cons7 took the -r8 value of gfortran's folded (25.e-6)**3 / (5.e-6)**3 rounded to float;
  real\*4 folds them in single precision.
- FP32 build, NSSL: 19 PARAMETERs (xvrmx0, cwc1, eci, bfnu0, ...) and 10 literal powers in the kernel ((2.*50.e-6)**3
  ...) took float(-r8 value) instead of real\*4's single-precision fold; c1sw multiplied in double; the five vectorised
  pow sites (_ZGVbN4vv_powf in real\*4) called the scalar powf.
- NSSL (FP64 and FP32): MAX / MIN with a literal returned the variable on a tie (-0.0 against 0.0, QNCCN) where
  gfortran returns the constant (it moves the constant to the second operand); the 131 calls take the constant
  second. No FP64 suite case reached a -0.0 there.
- FP32 build: Noah's LSMINIT SNOALB after the nest feedback (rdmaxalb = false) computed MAXALB / 100 in double
  instead of REAL; the unused averaging branch of the integer feedback kernel summed in double.
- MAX / MIN with a zero literal in the other ported schemes (FP64 and FP32, host and device): gfortran -O2 returns
  the constant on a tie (-0.0 against 0.0), whichever side the source writes it on; 267 calls whose helper returned
  the variable now take the constant on the helper's winning side (G3, Grell-Freitas, MSKF, Tiedtke, BouLac, QNSE
  mass flux, Noah, Noah-MP, RUC, the lake model, Kessler, Morrison, Thompson, P3, NSSL (one left), WSM3 / 5 / 6, WDM5 / 6,
  observation nudging, real.exe and the p / z level diagnostics). Noah's EC = MIN(CMC2MS, EC) took CMC2MS on a tie.
  No suite case reached such a tie.
- tools/maxlit.py lists every two-operand MAX / MIN with a floating zero literal in src/ and whether its helper
  returns the constant on a tie (`--bad`, ctest maxlit; `--wrf` matches the sites to WRF's Fortran; `--fix`). The
  column test test_phys_noah_negzero writes every zero of the generated inputs as -0.0 (tests/phys/negzero).

## 1.6.2 (2026-11-30)

### Changed
- The FP32 build refuses nwp_diagnostics = 1, p_lev_diags / z_lev_diags and the tslist time series: they are proven
  against WRF -r8 only (suite cases NWP1, PL1, PL2, ZL1, ZL2, TS1, TS2) and had run without a real\*4 reference. The
  translator warns that they match WRF in FP64 only (tests/verify/fp32_guard_test.py, ctest fp32_guard).

### Added
- CUDA FP64 twins (tolerance 0) of the v1.6.1 / v1.6.2 suite cases that had CPU FP64 cases only: NMPN3, TAN3, P3N3,
  P3NCN3, RUCN3, UCN3, LKN3, LKN3M, NSN3, D6N3, D5N3, D6HN3, D6CN3, TWN3, TW2N3, SRN3, TSN3 (and their restarted
  variants), PL1, PL2, ZL1, ZL2 (72 cases). tests/verify/selftest.py fails when a case tag has CPU FP64 cases and no
  CUDA FP64 case, unless tests/verify/cases/__init__.py's NO_GPU_TWIN gives the reason; wrf_suite.py --cuda-dp lists
  such cases.
- YSU's topographic wind correction (topo_wind = 1, 2) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8:
  start_em's CTOPO / CTOPO2 on the nest's blended terrain and on the parent's fed-back terrain, CTOPO / CTOPO2 fed
  back after every parent step, restart (suite cases TWN3, TWN3R, TW2N3). Refused on nests: FP32 (no real\*4
  reference), topo_wind differing between the domains, decomposed runs.
- Slope-dependent radiation (slope_rad = 1) and terrain shadows (topo_shading = 1) on two-way nests, CPU FP64,
  identical to WRF 4.8.0 -r8: start_em's SLOPE / SLP_AZI on the nest's blended and the parent's fed-back terrain,
  SLOPE / SLP_AZI fed back after every parent step and read from the restart file, the nest's HGT_SHAD boundary
  rows from its own values at the nest force (bdy_interp) and toposhad_init's nested branch (suite cases SRN3,
  SRN3R, TSN3, TSN3R: 5 h through sunrise, restarted at 150 min). Refused on nests: FP32, terrain options or shadlen
  differing between the domains, decomposed runs.
- WDM6 and WDM5 (mp_physics = 16, 14) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8: QNCCN / QNCLOUD /
  QNRAIN interpolated, fed back and smoothed as the other scalars, the nest's QNCCN boundaries from the parent,
  restart (suite cases D6N3, D6N3R, D5N3; hail_opt 1 and ccn_conc: D6HN3, D6CN3). The FP32 build refuses WDM on nests (no real\*4 reference).
- The NSSL 2-moment microphysics (mp_physics = 18 with its defaults, and 17) on two-way nests, CPU FP64, identical
  to WRF 4.8.0 -r8d8: the NSSL species interpolated, fed back and smoothed as the other scalars, restart (suite cases
  NSN3, NSN3R). The FP32 build refuses NSSL on nests (no real\*4 reference).
- The CLM lake model (sf_lake_physics = 1) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8: the nest's lake
  state from the parent at its start (interp_mask_water_field: with LAKEFLAG = 1 input the parent's coarse point),
  lakeini keeping SAVEDTKE12D, T_GRND2D, WATSAT3D, CSOL3D, TKMG3D, TKDRY3D, TKSATU3D, ZI3D and H2OSOI_VOL3D off the
  lakes as WRF does, lakeini on the parent after the feedback, restart (suite cases LKN3, LKN3R, LKN3M). Refused on
  nests: FP32 (no real\*4 reference), lake options differing between the domains, nest inputs with LU_INDEX = ISLAKE
  and decomposed runs.
- The single-layer UCM (sf_urban_physics = 1) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8: the UCM state
  fed back (Registry), urban_var_init on the parent after the feedback (suite case UCN3). Refused on nests: FP32 (no
  real\*4 reference) and use_wudapt_lcz = 1 (not proven); restarts with the UCM stay unported.
- The RUC LSM (sf_surface_physics = 3) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8: the RUC fields fed
  back (Registry), RUCLSMINIT on the parent after the feedback (MAVAIL, ZNT, SH2O, SMFR3D), restart (suite cases
  RUCN3, RUCN3R on real.exe's RUC inputs of both domains): 9 soil levels with sfclayrev; 6 levels and MYJSFC / MYJ
  are refused on nests, as is the FP32 build (no real\*4 reference).

### Fixed
- CUDA builds: a min / max selection with a NaN operand that passes the NaN through (`c_min(0.0f, x)`,
  `std::min(x, 0.0f)` in device code: `0 < x ? 0 : x`) gives x's own bits, as x86 does. ptxas (13.0 and 13.1, sm_89
  and sm_120) folded v1.6.1's PTX setp + selp against a zero into FMNMX.NAN, which returns the canonical NaN
  0x7fffffff instead (the sign and payload of a NaN were lost; zeros and subnormals were already right). sel_lt /
  sel_gt now compare and select on the device in the integer domain (inline PTX: the operands' bits as signed keys,
  +0 and -0 equal, a NaN unordered; selp on the bits), FP32 and FP64, so neither nvcc nor ptxas has a floating-point
  comparison to fold; the host's code is unchanged. tests/unit/test_device_minmax.cpp is now strict: results bit for
  bit, a NaN's sign and payload included, with NaNs carrying payloads and more constant-zero forms among its inputs.

## 1.6.1 (2026-11-29)

### Added
- P3 (mp_physics = 50, 51) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8d8: TH_OLD / QV_OLD fed back and
  smoothed with the state (Registry rusd), the other P3 scalars as before (suite cases P3N3, P3N3R, P3NCN3). The FP32
  build refuses P3 on nests (no real\*4 reference).
- The Purdue Lin microphysics (mp_physics = 2, WRF 4.8.0 module_mp_lin.F: lin_et_al, clphy1d, satadj; its
  sub-stepped fall of rain, snow, graupel and cloud ice, the Lin / Rutledge-Hobbs processes, the saturation
  adjustment, RAINNC / SNOWNC / GRAUPELNC / SR), identical to WRF -r8 in CPU FP64 and to WRF real\*4 in CPU FP32 (suite
  cases L4, L4R restarted at 30 min, and L4 in FP32; column test tests/phys/mp_lin against WRF's compiled lin_et_al in
  both precisions), and on two-way nests in CPU FP64 (LINN3, LINN3R; the FP32 build refuses Lin nests: no real\*4
  reference); CUDA twins of the cases. Real data only; do_radar_ref = 1 (refl10cm_lin, DOUBLE PRECISION, quad in
  a -r8 WRF), nwp_diagnostics, progn = 1, the MYNN and ACM2 PBL schemes (not proven) and the ideal cases are refused.
- The aerosol-aware Thompson (mp_physics = 28) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8d8: the nest's
  QNWFA, QNIFA, QNBCA and QNWFA2D / QNIFA2D interpolated from the parent where wrfinput_d0N has none (thompson_init
  then keeps them), fed back with the other scalars (suite cases TAN3, TAN3R). The FP32 build refuses it on nests (no
  real\*4 reference).
- Noah-MP (sf_surface_physics = 4) on two-way nests, CPU FP64, identical to WRF 4.8.0 -r8 with the Registry fix of
  the Noah-MP integer fields' nest interpolation (cropcat, pgsxy, IRNUMSI / MI / FI with interp_fcni / copy_fcni;
  stock -r8 aborts at the nest's start with heap corruption): the nest's Noah-MP init, the feedback of the Noah-MP
  state, NoahmpWRFinit on the parent after the feedback and the restart (suite cases NMPN3, NMPN3R). The FP32 build
  refuses Noah-MP nests (no real\*4 reference case).
- Pressure- and height-level diagnostics: p_lev_diags = 1 (module_diag_pld.F: U_PL, V_PL, T_PL, RH_PL, GHT_PL, S_PL,
  TD_PL, Q_PL at press_levels; use_tot_or_hyd_p, extrap_below_grnd, p_lev_missing) on the auxhist23 stream and
  z_lev_diags = 1 (module_diag_zld.F: U_ZL ... P_ZL at z_levels, negative = above the ground; z_lev_missing) on
  auxhist22, byte-identical to WRF 4.8.0 (suite cases PL1, PL2, ZL1, ZL2): `[diags]` and `[output] auxhist22 /
  auxhist23`, translated from the namelist. The auxiliary history streams share one writer (auxhistN_outname,
  frames_per_auxhistN, iofields `+:h:N:`, the restart files' AUXHISTN alarms). One domain with column physics, from
  the start of the run.
- `cppwrf-run DIR` (also `cppwrf run DIR`, or `cppwrf DIR/namelist.input`) runs a WRF run directory in one command:
  real (cppwrf-realexe) when the model's inputs (wrfinput, wrfbdy, ...) are missing and metgrid.exe's met_em files
  are there (`--real auto|always|never`), then the model (cppwrf-wrf). The build is `--exe`, else `--mode`, else `CPPWRF_EXE`, else the
  GPU build of the visible GPU's backend (CUDA or HIP; CUDA_VISIBLE_DEVICES / HIP_VISIBLE_DEVICES /
  ROCR_VISIBLE_DEVICES hide the devices) or the CPU FP64 build; the namelist's unported options are named before
  anything runs. Bash completion for cppwrf-run.
- AMD mode: CMake `CPPWRF_LIBMVEC_VENDOR=amd` (default `intel`) computes glibc libmvec's vector log / log10, float powf
  and SSE4 acos / asin / tan with AMD's rcpps / rsqrtps to reproduce plain WRF on AMD CPUs. It uses one table for
  Zen 3, Zen 4 and Zen 5 (`src/core/libmvec_tables_amd.hpp`, `tools/libmvec_tables.py --amd`). The unit tests check
  the vendor's libmvec hashes. `P4`, `NMP1`, and `MYNN` matched plain WRF on AMD EPYC Zen 3/5 in CPU FP64.
  `tools/rcpps_fingerprint.cpp` checked the tables against CPU hardware fingerprints. The GPU implementation is
  built in. The NVIDIA device table check is recorded in [1.6.2 verification](docs/RELEASE_NOTES.md#162-verification).
- nwp_diagnostics = 1 (WRF's module_diag_nwp.F diagnostic_output_nwp and cal_helicity): WSPD10MAX, UP_HELI_MAX,
  W_UP_MAX, W_DN_MAX, W_MEAN, GRPL_MAX, REFD_MAX, HAIL_MAXK1 and HAIL_MAX2D in the history (and UH in the restart),
  the maxima over the namelist history_interval; check_a_mundo's do_radar_ref = 1, the reflectivity every step at the
  lowest level. Specified boundaries, one patch, not with Thompson. Suite case NWP1 (P4, WRF -r8 -fdefault-double-8)
  and the column test diag_nwp against WRF's compiled routines.
- Time series at tslist stations (share/wrf_tsin.F, share/wrf_timeseries.F, process_time_series = 1): `[output]
  tslist` (the translator and `cppwrf-wrf`: a file `tslist` next to the namelist), `max_ts_locs`, `ts_buf_size`,
  `max_ts_level`, `tslist_unstagger_winds`. Stations by LAT LON (Lambert conformal grids) or by I J,
  each at its nearest grid point; `PREFIX.dNN.TS` and the profiles `PREFIX.dNN.{UU,VV,WW,PH,TH,QV,PR}` written
  with the wrfout files, byte-identical to WRF 4.8.0's (suite cases TS1, TS2). Not with `run.tiles` / MPI ranks, ideal
  cases or `solar_diagnostics = 1`.

### Fixed
- CUDA builds: the min / max selections of the kernels give the CPU build's value on two zeros of opposite sign and
  on NaN operands, with the FP32 exception below. nvcc compiles a C++ conditional with a constant (`x < 0 ? x : 0`,
  `std::min(0.0, x)`) and std::fmin / std::fmax into PTX min / max, which order -0.0 below +0.0 and return the
  non-NaN operand (x86's minsd / maxsd return their second operand there): `min(-0.0, 0.)` was -0.0 on the device
  and +0.0 on the CPU. c_min / c_max, the std::min / std::max of device code (CPPWRF_STD_MIN / CPPWRF_STD_MAX),
  New Tiedtke's fmin_x86 / fmax_x86 and the local min / max helpers of the dycore, the nest interpolation and
  observation nudging select in PTX (setp + selp) on the device; the host's code is unchanged
  (tests/unit/test_device_minmax.cpp).
- Known issue in v1.6.1: on `sm_89` and `sm_120`, `ptxas` could fold an FP32 min/max against zero into an instruction
  that returned a canonical NaN. Version 1.6.2 preserves the selected NaN's sign and payload in the selection helpers
  for both variable and constant operands.
- FP32 nests whose time step is not a whole number (d01 20 s, ratio 3: 20 / 3 s): solve_em's dt_rk and dts and
  bdy_interp's rdt are computed from the REAL time step, as WRF real\*4 does (the double quotient rounded 1 ulp off and
  every field of both domains differed from the first nest step). A nest of a nest whose real\*4 time step differs
  from the FP32 build's (d01 20 s, ratios 3, 3) stops unless `cppwrf.allow_unverified = true`.
- A nest of a nest in domain 1's last step: its ringing history / auxhist3 frame is written after each parent step
  (med_last_solve_io) and again at the next one (med_before_solve_io). A second write of the same time rewrites the
  record but counts towards frames_per_outfile, as WRF's netCDF layer does (d03's history every 20 s on N3T: WRF
  splits wrfout_d03 at 2:40; CPPWRF wrote one file).
- Moving nests: d01's HT_COARSE in wrfrst is the terrain before each feedback (med_feedback_domain), not after it.
  A run resumed from a wrfrst file takes HT_COARSE from the file's HGT (med_nest_initial of a restart).
- Moving nests with observation nudging (WRF disables the nest's movement) or with passive tracers (not
  interpolated onto the uncovered strip) stop with an error; before, they ran with output that differs from WRF's.
- Nested runs: only domain 1's restart alarm writes restart files, every domain's at its ring, after the nests'
  feedback and moves (WRF's med_before_solve_io / med_restart_out); each nest's own alarm still rings on its clock
  (restart_flag, its WRF_ALARM_ISRINGING_51 / SECS_TIL_NEXT_RING_51). Before, each nest wrote its own files: before
  the move (a moving nest's wrfrst_d02 held the unmoved nest), and at its own ring times in a run resumed from WRF's
  wrfrst files whose nest alarm rings off domain 1's steps (a wrfrst_d02 in the middle of a parent step, none at
  domain 1's times). The restart interval no longer has to be a multiple of domain 1's time step (cppwrf and
  tools/wrf2cppwrf.py).
- A nest's DTBC in wrfrst: solve_em's REAL sum of the nest's steps (50 for three steps of 50 / 3 s, not the 2.8e-14 of
  the time since the parent step in double), 0 after a move (start_em).
- FP32 build resumed from a wrfrst file of a time that is not a whole minute: the restart alarm's RingTime from the
  restart step, not from XTIME (REAL minutes, 516 s read as 516.0000229 s: the ring came one step late and every later
  restart file with it).
- WRF_ALARM_SECS_TIL_NEXT_RING_01 / 04 / 30 / 36 of wrfrst: the whole seconds of the exact clock truncated, not
  rounded (a time step of 60 / 11 s: 6 s at 114 6/11 s, as WRF 4.8.0 writes, not 5).
- Grid nudging resumed from a WRF wrfrst file: input_wrf's WRFU_AlarmSet leaves AUXINPUT10_ALARM without StopTime, so
  the analyses past gfdda_end_h are read as in WRF (they were skipped).
- CPPWRF's own restart file records the build's precision; an FP64 build refuses an FP32 build's file (and the other
  way round) instead of converting its fields.
- tools/cppwrf-wrf: a resumed run's run.run_time with every digit (`:g` rounded 1036815 s to 1036820 s).
- tools/wrf2cppwrf.py: restart_interval_d / _h / _s as WRF's set_timekeeping adds them (they were refused).
- 2-D (x-z) runs with diff_opt 2 or damp_opt 2: the launches over the v rows run over row 0 once (with the j stride
  0, rows 0 and 1 are the same points: two iterations wrote them, a race in threaded and GPU builds) and the v
  tendencies are not computed (v is not advanced in 2-D; they were added twice). Outputs unchanged.
- Decomposed runs (tiles, MPI ranks): no two live fields share a view data pointer (element (0, 0, 0), outside the
  allocation of a patch away from the origin). A field whose pointer another field had takes another allocation;
  before, the exchanges by view (diff_opt 2's deformations and stresses) could find the other field.
- tile::max_each (Noah's land-ice RC, Tiedtke's row flag across patches): every worker folds the values in worker
  order, so all keep the same bits (a NaN of one worker, +0 and -0 included).
- run.ranks / CPPWRF_RANKS asking for several MPI ranks in a process that is the only one (a build without
  CPPWRF_MPI, or an mpirun of another MPI library) stops with an error instead of running the whole case; also an
  ensemble member's own run.ranks. The PxQ value is parsed strictly (a count beyond an int, as 4294967297x1, was
  read as 1x1; trailing text was ignored).
- HIP builds with an Open MPI built without ROCm: run.gpu_aware_mpi = on is refused at the start, as with CUDA (the
  halo exchanges handed device buffers to a host-only transport).

- cppwrf-run: `--vortex-following` passes the namelist check (the check translated without it and refused
  vortex_interval and the other vortex options); `--exe` with `--mode` of another build stops; `--mode` and the
  cppwrf_real binary are checked before real runs; a restart run does not run real (`--real always` with restart
  stops); the inputs checked before the run include wrfinput_dNN of input_from_file nests, wrflowinp_dNN with
  sst_update and wrffdda_dNN with grid_fdda; a broken symbolic link among the inputs is reported, not a crash.
- cppwrf-wrf / cppwrf-run: a run directory whose path holds a line break, '#', ';' or `${` stops with an error (it
  would have changed run.ini or been expanded as an environment variable); tools/wrf2cppwrf.py refuses line breaks in
  values as it does '#' and ';'.
- MPI builds: `cppwrf --version` answers with CPPWRF_RANKS set; a one-process world checks run.ranks / CPPWRF_RANKS
  once, strictly (CPPWRF_RANKS=2 was reported as "the only MPI rank", not as a PxQ error).
- Nests: a `[dNN] dt` equal to the parent's dt / parent_time_step_ratio within rounding keeps the exact quotient (it
  replaced it, and a deeper nest of an FP64 build stopped with the FP32 build's time-step error, now only checked in
  the FP32 build).
- tests/phys/mp_thompson configured on its own takes `CPPWRF_LIBMVEC_VENDOR` (amd compiled the drivers with the Intel
  tables).

### Changed
- Docker and Apptainer images run `cppwrf-run` in the current (mounted) directory by default; flags alone after the
  image name (`docker run IMAGE --mode gpu-fp64`) go to cppwrf-run, `quickstart` runs the bundled GFS forecast.
- The CMake project enables C as well as C++ (CMake 3.25's FindHDF5 compiles a C test; Debian 12); compiled outputs
  are byte-identical. The Apptainer recipes name gcc-14 as the C compiler.
- Moving nests (prescribed moves) with restart files within the run need cppwrf.allow_unverified: the moved nest's
  wrfrst files are written after the move, but restart-only fields of a moved nest still differ from WRF's (RHO, WW,
  RUBLTEN / RVBLTEN of the new strip, DEFOR11 / DEFOR22 / DIV at the top, and the preset-moves
  build's XI / XJ / VC_I / VC_J and COMPUTE_VORTEX_CENTER_ALARM); the history is identical.

## 1.6.0 (2026-11-27)

### Added
- The first AMD GPU run in one command (docs/HIP.md "First run on AMD hardware"): tools/amd/amd_run.sh builds HIP FP64,
  HIP FP32 identity, fast HIP FP32 and CPU FP64 on a ROCm node, fetches the suite's data from the public cppwrf-data
  releases, runs ctest, the device math proofs (tools/glibc_math*_proof_cuda.cu now compile for HIP too) and every GPU
  suite check of the CUDA proofs over the node's GPUs, compares the HIP FP64 outputs with the CUDA FP64 build's directly
  (the hashes of every variable of every output file: wrf_suite.py --hash-out, tests/verify/out_hashes.py) and writes a
  summary; resumable, keyed by the binaries. wrf_suite.py takes the HIP binaries as --hip-dp / --hip-sp-id / --hip (the
  cuda_dp / cuda_sp_id / cuda checks); the Python package counts HIP binaries as the GPU modes. New ctest
  test_device_ieee: the device's IEEE arithmetic (+ - * /, sqrt, fma, conversions, rounding functions, fmod, ldexp, fmax
  / fmin, lround, a * b + c written out, a + 0) against the host's and against explicit oracles (x86's maxsd / minsd,
  two roundings, signed zeros), bit for bit, edge values, signaling NaNs and subnormal results included (CPU and CUDA
  builds: unchanged results).
- Moving nests with prescribed moves (docs/NESTING.md "Moving nests", USER_GUIDE section 6): `num_moves`, `move_id`,
  `move_interval`, `move_cd_x`, `move_cd_y` and `corral_dist` as WRF 4.8.0 dmpar built with preset moves
  (`-DMOVE_NESTS`) runs them: share/mediation_nest_move.F's time_for_move2 and corral check, shift_domain_em,
  med_interp_domain in inc/nest_interpdown_interp.inc's order (data/wrf_schema/nest_interpdown-4.8.0.tsv), the moved
  nest's start_domain (base state, terrain slopes, phy_init on the new points) and NEST_POS, I_PARENT_START /
  J_PARENT_START of the moved nest in the files; translated by tools/wrf2cppwrf.py. For a nest of domain 1 without
  nests of its own or siblings, parent_grid_ratio up to 3, the moving nest's physics mp_physics 0 / 6, cu_physics 0 / 1,
  bl_pbl_physics 0 / 1, sf_sfclay_physics 0 / 1, sf_surface_physics 0 / 2, ra_lw / ra_sw_physics 0 / 4, a fixed time
  step, no tiles or MPI ranks and no resumed run; other cases stop with an error. Verified: the suite cases MV1 (four
  moves, 3 parent steps and 1 h) and MV2 (moves cancelled by the corral) equal WRF's dmpar runs (one MPI rank) on both
  domains at tolerance 0 on the CPU and in CUDA FP64, MV1 also in CPU FP32 against WRF real\*4. The option has no row in
  data/option_tiers.txt (the table is empty again) and needs no `allow_unverified`. Vortex following and
  `time_to_move` stay rejected.
- Vortex-following nests (docs/NESTING.md "Vortex-following nests", USER_GUIDE section 6): `[domains] vortex_following
  = true` as WRF 4.8.0 built with configure nesting 3 (`-DMOVE_NESTS -DVORTEX_CENTER`) runs it (time_for_move2's vortex
  branch, compute_500mb_height, vortex_interval, max_vortex_speed, track_level, time_to_move, corral_dist), with the
  restrictions of the prescribed moves and one nest; tools/wrf2cppwrf.py and tools/cppwrf-wrf `--vortex-following`
  (the namelist cannot say how WRF was built). Differential test tests/nest/vortex against WRF's
  compute_500mb_height. Verified: the suite cases VX1 and VX2 are identical to WRF dmpar (one MPI rank) on both domains
  at tolerance 0 on the CPU and in CUDA FP64, VX1 also in CPU FP32 against WRF real\*4.
- CLM lake model, sf_lake_physics = 1 (WRF's module_sf_lake.F: lakeini and Lake) with Noah or Noah-MP, use_lakedepth,
  lakedepth_default and lake_min_elev on one real-data domain, history and restart fields, translated by
  tools/wrf2cppwrf.py; column test tests/phys/sf_lake. Verified: LK1, LK2, LK3, LKV, LKN and restart_lk1 identical to
  WRF at tolerance 0 on the CPU and in CUDA FP64.
- Observation nudging, obs_nudge_opt = 1 (module_fddaobs_rtfdda.F, module_fddaobs_driver.F, wrf_fddaobs_in.F) and its
  &fdda options on Lambert conformal grids, translated by tools/wrf2cppwrf.py. Verified: OB1, OB2, OB3, OB4, OB9, OBN,
  OB1R and the files test ob1 identical to WRF at tolerance 0 on the CPU, OB1 ... OBN also in CUDA FP64.
- Docker: CPU and CUDA images with WPS 4.6.0, the WRF 4.8.0 run tables and a one-command quickstart
  (docs/QUICKSTART.md); a workflow builds, smoke-tests and publishes them to GHCR; base images pinned by digest; the
  CUDA image also for sm_75.
- tools/kaggle: the release GPU proof in shards (two T4 per session, one suite worker per GPU) and one performance
  session (kaggle_perf.sh).

### Changed
- The split / batched forms (WSM6 in column stages, launch fusion, the Kain-Fritsch, MYJ and
  QNSE column work buffer) only in the FP64 builds and the CUDA FP32 identity build (`CPPWRF_SPLIT_PATHS`); the CUDA
  FP32 identity build now uses all three, with byte-identical output files.

### Fixed
- glibc's math in the GPU builds and the FP32 builds' own float functions: asin, acos, log10, tgamma (and asinf, acosf,
  log10f, tgammaf) go through the x86-64 libm's SVID wrappers (math/w_*_compat.c) as the public functions WRF and the
  CPU FP64 build call do, so a domain error (|x| > 1, a negative argument of log10, a negative integer or -inf of
  tgamma) returns libm's +NaN instead of the kernel's -NaN (the device's canonical NaN on GPUs); libmvec's vector
  log10 calls the wrapper for its special lanes as well (src/core/glibc_math_compat.hpp, glibc_mathf_compat.hpp;
  core/glibc_math.hpp, glibc_mathf.hpp unchanged). Every in-domain result is unchanged (P1, P4 byte-identical in CPU
  FP64 and FP32, CUDA FP64 and FP32 identity). New ctest test_libm_special: cppwrf::libm, libmvec's lanes, the float
  ports and the FP32 executables' C functions against the system libm / libmvec on special inputs, bit for bit, on
  the host and (GPU builds) on the device.
- HIP builds (no CUDA or CPU change of any result; docs/HIP.md "Bit-identity review"): a launch carries its ensemble
  member's fatal slot as a kernel argument (HIP kernels cannot read their dynamic shared memory size, CUDA's carrier),
  so HIP threads ensembles have per-member device flags as on CUDA; fmax / fmin in HIP builds (device and clang's host
  pass) as x86's maxsd / minsd in glibc 2.41's fmax / fmin, for two zeros of opposite sign and NaNs (fmax_x86 /
  fmin_x86, and fmax_x86_k / fmin_x86_k where the Fortran has a zero constant first, which keep it on a tie as
  gfortran's code and g++'s call do: New Tiedtke, the nest interpolation; CPU and CUDA builds compile v1.5.0's std::fmax
  / std::fmin token for token); lround_x86 on the HIP device returns LONG_MIN below -2^63 as x86 does; correctly rounded
  float division and square root made explicit, clang's host pass kept from turning pow(2, x) into exp2(x), more
  value-changing HIP flags refused (also -fno-signed-zeros and every flushing denormal mode) and ROCm 6.0 required
  (correctly rounded double square root); a HIP launch whose kernel arguments with the 256 hidden bytes would exceed 4
  KiB passes no oversized arguments: a batch or fused launch runs its parts one by one (the fused kernel is no longer
  instantiated), a single kernel (the urban LSM's) reads its functor from a device copy; the fatal slot's shared-memory
  word is written and read with relaxed atomics. test_libmvec_f4 reports but does not fail its differences from a system
  libmvec of another glibc than 2.41 (as test_glibc_mathf).
- Edge rows and spec zone of a moved nest as WRF has them: smag2d_km leaves the edge rows and columns of a specified or
  nested domain untouched (module_diffusion_em.F computes xkmh, xkmv, xkhh on ids+1 .. ide-2 only; CPPWRF zeroed
  them), grid%sr is zeroed over the whole array before the microphysics (solve_em.F), and moist_physics_prep_em /
  moist_physics_finish_em run on the tile without the spec zone (solve_em.F). On a domain that does not move these
  values were already WRF's: the full CPU suite passes unchanged.
- Kessler (mp_physics = 1) with column physics zeroes SR before the microphysics as solve_em.F does for every
  mp_physics /= 0: a run resumed from a wrfrst file with SR /= 0 wrote the file's SR on (WRF: 0 after the first step).
- An ideal domain with specified boundaries on one axis only (other than WRF's channel: specified y with periodic x) is
  an error: WRF cannot express it, and the microphysics ran on columns its prep had not set.
- tests/phys/libmvec_intel: Intel's 4-lane powf (_ZGVbN4vv_powf) in the preload as well, so WRF real\*4 references made
  on AMD runners equal the Intel ones; also Intel's acos, asin, tan, acosf, asinf and tanf.
- Nest interpolation: SINT's signs of zero as WRF computes them (share/sint.F).
- test_libm_special: skipped on a glibc other than 2.41; every float special value and cppwrf::libm's float overloads
  on the device. The verification harness reads a reference's later history files (frames_per_outfile).
- test_device_ieee is compiled with --fmad=false in every CUDA build: the fast FP32 build's --fmad=true contracted its
  own a * b + c check (a test-only flag; no model code changed).

## 1.5.0 (2026-11-24)

### Added
- Ensembles in one process (docs/ENSEMBLE.md, USER_GUIDE section 7): an `[ensemble]` section (`members`,
  `memberI` = '|'-separated overrides, `mode` = threads | sequential) runs every member of a single-domain
  configuration; with threads each member has its own host thread, CUDA stream, graphs and fields on the one GPU,
  sharing the stack reserve and the device tables; the members' host work runs one member at a time. Every member's
  files are byte-identical to its single run (ctest `ensemble`; `--set ensemble.member=I` runs member I alone).
  Single runs are unchanged.

### Changed
- Halo exchanges of a decomposed run (tiles, MPI ranks; docs/MPI.md section 3.4): each exchange is planned once and
  the plan kept (the boxes, their offsets in one send and one receive buffer, on the GPU a device table of them); the
  boxes go out with one pack launch and come in with one unpack launch on the worker's stream (were one launch per
  field and peer) and no device-wide wait (were two per exchange); MPI ranks post every receive before the sends and
  wait once (`MPI_Irecv` / `MPI_Isend` / `MPI_Waitall` on a duplicate of `MPI_COMM_WORLD`; were a blocking
  `MPI_Probe` / `MPI_Recv` per peer), from and into persistent buffers: device buffers handed to a GPU-aware MPI
  (`run.gpu_aware_mpi = auto | on | off`, `CPPWRF_GPU_AWARE_MPI`; auto: when the library reports at run time that it
  takes device memory) or pinned host buffers with one asynchronous copy per direction (were pageable buffers copied
  per message). The maxima, fatal codes, per-row reductions and owner broadcasts of MPI ranks are one `MPI_Allgather`
  each (were a message from every rank to every other), combined in worker order as before. An MPI rank of a GPU
  build runs its time steps as CUDA graphs (segments between its exchanges and fatal checks) and prepares the next
  step while the device runs the last, as one process does (`CPPWRF_GRAPHS=0`: without). The values are bytes copied
  between the same points as before: every output is unchanged in every layout and build. `CPPWRF_HALO_STATS=1`
  prints each worker's exchanges; `CPPWRF_TILE_DEVICE_BUFFERS=1` runs tiles over the device-buffer path (a check).
  tools/kaggle/kaggle_mpi.sh: layouts `L@on` / `L@off` force the transport, env.txt names whether Open MPI was built
  with CUDA.
- Acoustic steps of a decomposed run (docs/MPI.md section 3.4): the halo fills of a Runge-Kutta
  stage are merged where no launch between two of them reads the first one's halo or writes its fields (the start of
  the stage: three fills as one after calc_p_rho, without u_2 / v_2, whose halos the fill after advance_uv refreshes
  before any reader; each small step's mu_2 / mudf / muts with ph_2 / p / al; the last small step's with the stage's
  ru_m / rv_m / ww_m), 49 exchanges per time step instead of 65 on P8 (n_sound 4); the fill before each advance_uv is
  begun before advance_uv's interior points (those one point inside the patch) and finished after them, so the
  transfer runs while the GPU computes them (`FillAsync`, `launch_interior` / `launch_rest`; the wait is for a marker
  behind the pack, not for the stream; under CUDA graphs a segment ends at the marker). Every launch reads the
  values it read before: outputs unchanged in every layout and build. `CPPWRF_HALO_OVERLAP=0` launches
  advance_uv at once after the fill; `CPPWRF_HALO_STATS=1` now also prints the time of every exchange's parts (pack,
  wait for the stream, transfer, unpack) per plan and of the other collectives.
- WRF-format output off the model's thread (files unchanged, byte for byte): the values of a wrfout / auxhist3 /
  wrfrst record are copied from the model's fields as before, then a writer thread makes the record's NetCDF calls
  (Times, the puts in order, nc_sync) while the model steps on. One NetCDF lock for the process: the model's thread
  holds it outside its time steps (its readers of wrfinput, wrflowinp, wrffdda, restart files), the writer takes it per
  call. New key `output.write_queue_mb` (default 1024: the memory of the records waiting; 0 writes in the model's
  thread as before); a writer error stops the run at the next step or at the end with the same message. Decomposed runs
  (tiles, MPI ranks) write in the model's thread. The precomputed chunks are kept per record (a wrfrst file and the
  history frame of the same time no longer take each other's), and the replacement of HDF5's deflate filter is used
  only with HDF5 1.10 to 1.14 (another version keeps HDF5's own filter: the same bytes); docs/PERF.md IO2.

### Fixed
- Ensembles and the output writer, second audit: HIP builds read the device fatal flag where HIP kernels raise it
  (one word for every launch; was a member's own slot, never written: a HIP threads ensemble missed every device
  stop); every directory a member writes to is its own in every `output.format` (`wrfout` members' run.json,
  diag.csv and native restarts in `output.dir` included, one member's `output.dir` against another's WRF directory,
  the subdirectories of namelist stream names; a date tag in a stream name's directory is refused);
  `CPPWRF_G3_DUMP` is refused in an ensemble. The writer thread keeps each member's records apart: a writer error is
  the member's whose file it was writing and names the file (single runs: the file too), the other members' records
  are written on, and a member that ends waits for its own records only; members woken together re-check the queue's
  cap; a new file of the same path is not created after a writer error found while waiting for the old one; open
  files are keyed by their resolved path (symbolic links). Precomputed chunks are taken by their own record's group
  only (a thread without a group: any); the HDF5 filter replacement also requires the headers' minor version, an even
  minor version and one HDF5 library in the process. Halo fingerprints include the field's domain and extents and a
  periodic line's arguments; GPU halo padding is sent as zeros.
- MPI runs: `run.gpu_aware_mpi = on` is refused at the start when the library of a rank reports that it does not
  take device memory (was a crash in the transport; a library that cannot say is still taken at the setting's word).
  A rank that stops names itself and the MPI operation it was in (MPI errors are returned and reported with MPI's
  error string; a fatal signal, MPI_Abort and an exit without MPI_Finalize print the rank and the operation);
  wrf_suite.py keeps a failed run's whole log beside its output directory (`<dir>.failed.log`) and quotes its error
  lines.
- Ensembles: convtrans_prep's averaging counter (WRF's SAVE `stepave_count`) is each run's own (one per run, shared
  by its domains) instead of one per host thread, so a sequential member no longer inherits the previous member's
  count (in its restart file, or as a divisor after a WRF restart). WRF fatal flags are per member (a slot per member
  thread; on CUDA the slot travels with each launch): one member's fatal code no longer stops another member, and a
  stopping member reads its pending checks before its destructors. `output.wrf_dir` is a per-member root as
  `output.dir`; member directories are compared as resolved paths; stream names that leave the WRF directory and
  debugging dumps are refused. Members run with the output writer thread (one NetCDF lock for the members' host work
  and the writer). A member thread that cannot be started stops the ensemble cleanly; a member thread frees its
  stream, graphs, flag slots and work buffer at its end.
- Decomposed runs: CPPWRF_TILE_TRACE only prints (a rank-local setting changed the transport of the collectives and
  could hang an MPI run); halo messages carry a fingerprint of their boxes (fields, element sizes, extents; device
  buffers: a host header beside each message) checked before any byte is unpacked, and periodic lines and per-level
  maxima have kinds of their own; `run.gpu_aware_mpi = auto` hands device buffers to MPI only when every rank's
  library takes them (rank 0's mode for all); counts and request storage are checked before the first post and a
  failed post or wait aborts with the buffers alive; a field given twice to one exchange is exchanged once; alignment
  padding is sent as zeros; the duplicated communicator is freed after a successful run.
- Fatal checks: every flag copy, reset and wait is checked (a failed transfer stops the run instead of reading 0);
  a pinned slot is cleared before its copy; the flag of Noah's land preprocessing (urban LAI) is checked right after
  it, before land SFLX and the dumps use its columns.
- Output writer thread (output.write_queue_mb): a file whose path is still open on the writer thread (a fixed
  history_outname with frames_per_outfile = 1) waits for the queued records before it is created (HDF5 refused it);
  the queue is configured once per process (a nest or member with another value is refused; a synchronous record
  waits for the queued ones); a writer error that surfaces only at the end of a run stopped by non-finite values
  gives exit status 2; no new stream or restart file after a known writer error; the NetCDF lock's ownership is one
  state per thread; the end of the process joins the writer whatever it threw; an oversized write_queue_mb is
  refused instead of wrapping.
- NetCDF-4 output: the staged bytes of a variable belong to the record before their chunks are queued, and a chunk
  that cannot be queued or compressed is no longer counted, so an error between staging and writing waits for the
  queued compression and then frees the bytes.
- CPPWRF_TILE_CHECK (CPU tiles): a decomposed run's host copies of Noah's RC at the land-ice points and of
  Tiedtke's row flag now count as the launches of the one-patch run they stand for (KNoahRcLast, KNoahRs, KRowAny),
  and leave n_rclast and the row flag as those launches do (the row flag at every point of the row, Tiedtke reading
  its own point's); the check had compared each later launch with the reference run's launch two (Noah) or one
  (Tiedtke) before and stopped at the first land-ice point (P8, D0V) or Tiedtke row with convection. A false alarm:
  the values were the same, every output is unchanged. New suite cases real_p8_r8_fp64_cpu_t2x2_chk and
  real_d0v_r8_fp64_cpu_10min_t2x2_chk run tiles with the check (suite.tile_check).

## 1.4.0 (2026-11-24)

### Changed
- CPPWRF's own restart file (`restart_<step>.nc`) no longer depends on the decomposition: a decomposed run (tiles,
  MPI ranks) writes the halo points of its fields beyond the domain's edges (`HALO_<name>`, gathered from the edge
  patches) as a run of one patch does, and a decomposed run resumed from the file sets them in every patch that holds
  them. Before, a decomposed run's file had no `HALO_<name>` and a decomposed resume refilled those points from the
  domain's values. WRF-format wrfrst files and every model output are unchanged. Suite: `real_p4_r8_fp64_cpu_rst_t2x2` and
  `ideal_quarter_ss_k2_fp64_cpu_rst_t2x2` (every restart file of a 2 x 2 run identical to the one-patch run's, all
  variables and attributes; quarter_ss periodic) and
  `real_p4_r8_fp64_cpu_chain_t2x2` (P4's restart chain in 2 x 2 tiles).
- docs/MPI.md section 6: the CUDA FP64 build with MPI on two T4 GPUs of one Kaggle node (`tools/kaggle/kaggle_mpi.sh`):
  seven cuda_dp checks in seven layouts (one process, one rank, one rank per GPU, two ranks per GPU, tiles over the
  GPUs) equal the WRF references at tolerance 0.
- Verification: every suite check says what it compared (`[vs WRF tol 0]`, `[vs WRF rel L2]` or `[self only]`) and
  requires complete coverage: every scheduled frame, stream, domain and restart file of the configuration, one time
  window for compared and reference counts, no duplicate or clock-only records, integers compared exactly, variables
  without a Time dimension and the metadata of every file compared; a check with zero comparisons fails. Restart
  checks resume from WRF's own wrfrst file as WRF's resumed run was configured, and the P4, G2, P8, NMP1, SLAB1, N3
  and D0 restart chains are compared with WRF's runs of their configurations at tolerance 0 (were self-consistency
  checks). tools/gcp/suite_status.sh fails on any FAIL, SKIP or ERROR and reconciles the results with the cases
  requested. Mutation tests of the comparator and the harness: tests/verify/test_exact_mutations.py,
  test_harness_mutations.py, test_audit_mutations.py.
- Suite: N3T, three domains (d03 at 1.67 km inside d02 inside d01, two-way feedback, smooth_option 2, P4 physics),
  against WRF real\*8 at tolerance 0 on every domain, CPU and CUDA FP64. straka_wrf / straka_wrf_cuda (an RMS check
  against WRF real\*4) leave the suite; WRF's em_grav2d_x real\*8 run is ideal_grav2d_x_fp64_cpu / _cuda at tolerance 0.
- Build: CMake refuses x87 arithmetic (-mfpmath=387, -m32, -mno-sse2, -fexcess-precision=fast) and, in the CUDA FP64
  and FP32 identity builds, --fmad=true; precision.hpp asserts `__FLT_EVAL_METHOD__ == 0`.
- GPU nests and stepping (results unchanged): history-only feedback runs when the parent next reads the fields,
  smooth_option 2 without the field copies, the boundary slabs of a field in one launch, force and feedback as CUDA
  graphs; a step segment's graph is launched before the wait for the previous one; host uploads through a reusable
  per-thread buffer.
- GPU RRTMG SW (results unchanged): the SW prep's inatm_sw / setcoef_sw and taumol_sw run per (column, layer)
  (`KSwSetcoef`, `KSwLayer`), the layer of each band's solar source per column (`KSwSolfr`); the daytime shortwave measurements in docs/PERF.md.
- sfclayrev / YSU: `phys.shalwater_z0`, `phys.scm_force_flux != 0` and a nonzero U_FRAME / V_FRAME in wrfinput are
  refused (not ported; were ignored). The two options are checked with the model's options whichever schemes the
  run has, and the error names the value given; the translator names WRF's group (`&physics.shalwater_z0`,
  `&scm.scm_force_flux`). A run resumed from a wrfrst file refuses a nonzero U_FRAME / V_FRAME in that file too
  (WRF's Registry `ir`: the resumed wrf.exe takes the file's frame); the errors name the file and the value.
- CPPWRF's native restart format version is 7 (`sfc_var2d` / VAR and `HALO_<name>` in decomposed runs' files): a
  file of version 6 or older is refused with a pointer to the run's wrfrst file (native restart files belong to the
  sources that wrote them). Every `HALO_<name>` of a field the file has is required on reading. The file is written
  as `restart_<step>.nc.partial` and renamed once complete (fields and halo points).

### Fixed
- sfclayrev with fractional_seaice = 1: USTM_SEA is 0 on entry to every open-water call (WRF's automatic array has
  no defined value; CPPWRF carried the last call's) and ch = chs only in the non-fractional branch, as
  module_surface_driver.F.
- UOCE / VOCE (ocean currents) are read from wrfinput on a cold start (were 0); VAR (orographic variance) is carried
  in CPPWRF's restart file and read from WRF's wrfrst. Native restart files of earlier versions lack VAR and are not
  read (CPPWRF's native restart files are bound to the commit that wrote them; resume from wrfrst instead).
- YSU and sfclayrev use Fortran's MIN / MAX (the second argument on ties and NaN) instead of std::min / std::max
  (bit-neutral on every suite case); ysu_topdown_pblmix defaults to WRF's 1 in ysu::run_ysu.
- GPU step segments: a failed graph launch or a later device error reports the fatal flag the previous segment raised
  first; tile workers free their upload staging buffer at exit.
- ctest: real_vs_wrf and real_vs_wrf_runs each use a work directory of their own (they ran at once in one directory).
- Input and restart readers: the `HALO_<name>` variables of CPPWRF's restart file and the wrfinput's UOCE, VOCE, VAR,
  U_FRAME and V_FRAME are read only after their rank, dimension names and extents are checked (one record of a
  Time variable, `nc_get_vara_double`; every NetCDF return code checked): a rank-2 `HALO_` variable, a staggered
  UOCE or a frame value of several records was a buffer overrun and is now an error naming the file and the
  variable. The other wrfinput fields of the column physics read one record of their expected size. Tests:
  test_restart (the bounded read), ctest restart_guard (a rank-2 or missing `HALO_` variable and a version-6 file
  refused, one patch and 2 x 2), restart_resume (U_FRAME in a wrfrst file, V_FRAME and a staggered UOCE in wrfinput).
- backend.hpp: `c_min` / `c_max` are described as CPPWRF's explicit policy (the second operand on ties and NaN, the
  Fortran source order), not as every compiled WRF site's behaviour on NaN or signed zero.

## 1.3.0 (2026-11-22)

### Changed
- The GPU FP32 builds are WRF real\*4's arithmetic by default: CPPWRF_CUDA_FP32_IDENTITY (and CPPWRF_HIP_FP32_IDENTITY)
  default to ON, so `-DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF` builds the FP32 identity build, bit-identical to the
  CPU FP32 build and to stock WRF real\*4 on the configurations of docs/FP32_IDENTITY.md. The fast FP32 build (FMA
  contraction, CUDA's math library; identity takes 2.1 to 18.0 % longer in steady stepping than fast mode in the v1.3.0 paper benchmark (`9f9bb77`, Colab G4 RTX PRO 6000 Blackwell, history off)) is `-DCPPWRF_CUDA_FP32_IDENTITY=OFF`.
  The options have no effect on FP64 and CPU builds. The suite, benchmark, tiles and MPI tools that compare the fast
  build name it explicitly.
- Translator: aligned WRF namelist validation and automatic resets with WRF v4.8.0 (`share/module_check_a_mundo.F`,
  `share/input_wrf.F` and the physics/dynamics drivers). Automatic resets and inactive options now match WRF with a
  note instead of failing: ideal `hypsometric_opt = 2` resets to 1; `sf_urban_physics` copies the innermost domain's
  value on nested runs; MSKF (`cu_physics = 11`) resets any `icloud` to 1 and sets `cu_rad_feedback = .true.` before
  checking `cu_diag`; `o3input` resets to 0 for non-RRTMG radiation; `sst_update = 0` zeroes `io_form_auxinput4` and
  `auxinput4_interval*`; non-MYNN PBL resets `bl_mynn_edmf`, `bl_mynn_edmf_dd`, `bl_mynn_output` and `icloud_bl = 1`
  to 0; `bl_pbl_physics = 5, bl_mynn_edmf = 0, ishallow = 1` is accepted; `mp_physics = 28` resets any non-zero
  `grav_settling` to 0 before range checks; `ghg_input`, `idcor` and `hail_opt` values other than 1 follow WRF's 0
  branch; `nssl_*` flags accept any `< 0` as the default; `tice2tsk_if2cold` with `fractional_seaice = 0`, `lagday`
  with `tmn_update = 0`, `opt_thcnd` outside Noah, `cugd_avedx` / ensemble sizes outside Grell-3D, `shadlen` with
  `topo_shading = 0`, `scalar_pblmix = 1` with WSM3 / WSM5 / no PBL, `gwd_dx_factor` / `gwd_if_nonhyd` on domains
  with `gwd_opt = 0`, `chem_adv_opt` and moving-nest options at their Registry defaults are accepted. MYNN
  (`bl_pbl_physics = 5`) now accepts all ported microphysics with `qc, qi, qs` (4, 6, 8, 10, 14, 16, 17, 18) and
  ACM2 (`bl_pbl_physics = 7`) all ported microphysics with `qc, qi` (4, 6, 8, 10, 14, 16, 17, 18, 28, 50, 51).
  Stricter checks matching WRF: `zdamp >= ztop` is enforced only for `damp_opt = 2` (with ideal default `ztop = 15000`);
  omitted nest `parent_id` defaults to Registry 0 (rejected) instead of `dom_id - 1`; `vert_refine_fact = 0` is
  rejected; non-`max_domains` array options (`press_levels`, `z_levels`, `ocean_z`, ...) are checked across all
  supplied elements; child `s_we`/`s_sn` no longer inherit domain 1's value; fixed `DEFAULT_ONLY_OPTIONS` key
  `"grid_allowed"`.
- Licensing: SPDX expressions name the third-party terms of the files derived from other code (AER's RRTMG / RRTM:
  LicenseRef-AER-RRTMG, verbatim from the WRF source; UCAR's Noah-MP: LicenseRef-UCAR-NoahMP; glibc: LGPL-2.1-or-later;
  CORE-MATH: MIT; wrf-python: Apache-2.0); licenses/ holds each text, NOTICE.md lists every derived file,
  docs/LICENSING.md explains the combination. No code change.

### Fixed
- CPPWRF's own restart file records the simulation start (SIMULATION_START_DATE), and a run resumed from it dates
  its files from it, as from a wrfrst file: in a chain wrfrst -> restart_NNNNNN.nc -> resumed run with run.start_date
  = the restart time (the translation of a resumed run's namelist), every date of the last run shifted by the first
  restart time.
- CPPWRF's own restart file at a last step that does not ring, with a resumed run's RingTime still pending: the
  seconds to the alarm's next ring are those to the earlier of RingTime and PrevRingTime + interval (ESMF_ClockAdvance
  rings at either; was the seconds to RingTime), so that a run resumed from it with another restart.interval rings
  there. With the adaptive time step the file's seconds come from the clock (were from step * the current time
  step; such files are not read back, results unchanged).
- WRF_ALARM_SECS_TIL_NEXT_RING_51 with a time step that is not a whole number of seconds (time.dt_den, a nest's
  parent_dt / parent_time_step_ratio): the whole seconds of the exact clock (60 / 11 s and a 55 s interval: 50 s at
  60 s, was 51 s; n * dt lay just below the whole second).
- A run without column physics writes STEPBL and STEPCU of the configuration's phys.bldt / phys.cudt into its wrfrst
  files (bl_init, cu_init), as STEPRA and STEPFG; was the namelist's when the two differ.
- HIP builds: the tiled and MPI runs' halo exchange and gathers through the device staging buffer, the fast FP32
  build's 256-lane ordered sums and the refusal of CPPWRF_TILE_CHECK in src/core/tiles.cpp, as in CUDA builds (the
  host path copied the device fields with memcpy); MPI builds take the device UUID from hipDeviceGetUuid, which
  ROCm 5 has as well (hipDeviceProp_t has its uuid member from ROCm 6.0 on). CUDA and CPU builds unchanged.
- Translator: use_adaptive_time_step rounds the starting time step to 1/100 s before max_time_step and
  min_time_step, as adapt_timestep (time.dt 0.33 for 1/3 s; a starting time step below 0.005 s with min_time_step =
  0 is refused); a negative starting / max / min_time_step_den is refused; time_step = 0 without the adaptive time
  step is an error instead of a crash of the translator.
- Benchmark tools (tools/bench): failed builds, apt, report and Drive steps and failed runs fail the session (were
  reported with a time); release assets whole or in parts; WPS only for C2 without --data-lday; a timeout kills the
  run's process group and an OOM kill is not reported as a timeout; 1-based blocks of the history-on regime;
  linear-time power integration; the post-step write charged at idle power; at least one thread; relative SVG links.
- Suite: the CUDA tiled twin of the KESSKF case reads kesskf_data.tar (was skipped for its missing data).
- HIP builds: NSSL's power table as a constexpr function and adapt_timestep's static_assert outside device code
  (hipcc 6.4 refused both). CUDA and CPU builds unchanged.

## 1.2.3 (2026-11-22)

### Added
- Coverage waves 3 to 5 against WRF 4.8.0 runs (CPU FP64 exact, each with a CUDA FP64 twin): 17 references / 51
  cases (Noah-MP with fractional sea ice and sst_update, LES-like setups without a PBL scheme, Noah-MP with MYNN,
  ACM2, BouLac and QNSE, RUC with rdlai2d, grav_settling with other PBLs, the diffusion skip flags and
  mix_isotropic, Morrison and NSSL with other cumulus schemes, isftcflx 2 and iz0tlnd 2), 16 references / 48 cases
  with 57 and 89 levels (eight physics sets: the GPU kernels' level tiers above 48 levels on real data), 19
  references / 57 cases (YSU ysu_topdown_pblmix 0, kfeta_trigger 3, Grell-Freitas and Grell-3 without shallow
  convection and with clos_choice 1, 4, 7, 10, New Tiedtke on a nest, opt_thcnd 2, the slab scheme with ifsnow 0,
  kim_tofd, damp_opt 1, top_lid, Dudhia SW with WSM3 and RRTMG LW); data tars port_cov3_data.tar, port_cov4_data.tar, port_cov5_data.tar.
- CUDA FP64 twins of the 15 CPU-only tiled real cases (run.tiles layouts on the GPU).
- An opt-in AMD HIP / ROCm build path (CPPWRF_ENABLE_HIP, off by default; docs/HIP.md) through a CUDA / HIP runtime
  portability header. Not yet built or run on AMD hardware. CUDA and CPU builds unchanged.

### Fixed
- Files test: restart.end only for fixed time step runs (an adaptive run refuses it); CI planner (cppwrf-data
  ci/plan.py): at most 90 GiB of data per suite job.
- tools/bench/bench_stats.py: the speed-up table no longer fails from its second case (a loop variable hid the
  cases table).
- wrfrst files of a resumed run whose restart.interval is shorter than the restart file's seconds to the next ring:
  WRF_ALARM_SECS_TIL_NEXT_RING_51 is the interval - (time - PrevRingTime) of output_wrf at every ring, also at the
  rings by the interval before the file's pending RingTime (P1 resumed at 5 min from a 5-min interval with 1 min:
  60 s at 6, 7, 8, 9 min, was 240, 180, 120, 60 s; a run resumed from such a file rang again at the old RingTime).
  CPPWRF's own restart file of such a ring carries the same seconds.
- A run resumed from a wrfrst file dates its files from the file's SIMULATION_START_DATE (input_wrf), not from
  run.start_date: the translation of a resumed ideal run's namelist (start_\* = the restart time) run with
  run.restart_file wrote SIMULATION_START_DATE = the restart time and every date shifted by the restart time. The
  adaptive resume's clock from Times counts from that date as well. run.run_time still counts from the simulation
  start.
- FP32 builds: STEPRA, STEPBL, STEPCU and STEPFG of the wrfrst file (phy_init without the column physics, STEPRA
  from phys.radt, STEPFG without grid nudging) and topo_shading's STEPRA without radiation in WRF's REAL as ra_init,
  bl_init, cu_init and fg_init (radt 2.1 min, dt 12 s: 10, was 11). FP64 builds unchanged.
- Translator, use_adaptive_time_step: time.dt is adapt_timestep's first time step, starting_time_step /
  starting_time_step_den between max_time_step and min_time_step (their NINT(4, 8, 3 * MIN(dx, dy) / 1000) defaults
  with dx, dy of the Registry, 200 m, when the namelist has none), whatever time_step is; time_step = 0 without dx /
  dy or with a starting time step of 0 s raised to min_time_step was refused. The model computed the time step from
  [time] already; results unchanged.
- Nests of an INI: parent_grid_ratio >= 2 and the nest from parent cell 3 to 2 cells inside its parent's edge, as
  the translator checks (a ratio of 1 at the parent's edge read the parent's fields beyond their halo in the
  boundary interpolation).
- Tiedtke: the comment on cududv's level 0 (times pmfu(1) = cmfctop * pmfu(2) with a cloud top at level 2, where
  WRF's value is undefined; times 0 at level 3). No code change.

## 1.2.2 (2026-11-22)

### Documentation
- NOTICE.md: the parts derived from RRTMG / RRTM (AER) and Noah-MP (UCAR) stay under their own terms, which do not
  allow selling them or a work that contains them; a copy of CPPWRF with them may be redistributed free of charge,
  not sold. Nothing else changes.
- NOTICE.md: an additional permission under GPLv3 section 7 from the copyright holder of CPPWRF's own code: CPPWRF's
  code may be conveyed combined with those parts with the parts under AER's and UCAR's terms instead of the GPL.

### Added
- Suite: coverage wave 2, 18 WRF v4.8.0 r8 references (tests/verify/refs/cov2_refs.txt, cov2b_refs.txt; data
  port_cov2_data.tar, port_cov2b_data.tar) and 54 cases (36 CPU FP64, 18 CUDA FP64; tests/verify/cases/
  72_coverage2.py): WRF's tropical suite on P4 (TROP) and CONUS suite on the two-way nest N3 (CONL), the adaptive
  time step with cudt / bldt (ADCB, ADGT), cudt 5 / bldt 3 (CB53), MYNN with KF + cu_rad_feedback (MYKR) and BMJ +
  bmj_rad_feedback (MYBR), the UCM under MYJ (UMYJ), RRTM LW + Dudhia SW in daylight (RRDD), Grell-3D and
  Grell-Freitas-Li with cu_rad_feedback on a two-way nest (G3N, GFN), a one-way N3 (N3OW), use_mp_re 0 (MPRE0),
  o3input 0 / ghg_input 0 (O3G0), isfflx 0 (ISF0), advection orders 6 / 4 (ADV64), hail_opt 1 with radar
  reflectivity (HAIL), isftcflx 1 / iz0tlnd 1 (SFT1).
- `tools/fp32_double_rounding.py`: every decimal literal of src/ (and, with --data, text tables and namelists) whose
  rounding through binary64 to binary32 differs from gfortran's single rounding of a REAL literal; none does in
  src/, data/ or WRF v4.8.0's run directory (ctest fp32_double_rounding, fp32_double_rounding_tool).
- `tools/colab/colab_wrfref.sh` runs without a cloud bucket: data from Drive, else from the data-v1 release (parts
  checked against SHA256SUMS); `--dry-run` checks the reference list and where each tar is; a tar is staged only
  when every WRF run of the list succeeded.

### Changed
- RRTMG LW / SW, their shared code, the radiation driver and Dudhia SW compute in WRF's kind `rb` (the model's real:
  float in FP32 builds, double in FP64 builds; src/phys/ra_rrtmg_common/parkind.hpp); the table structs are templates
  on the real type and the WRF -r8 table dump is rounded member by member when an FP32 build reads it. FP64 builds
  unchanged.
- FP32 builds read the tables WRF READs into REAL (LANDUSE.TBL, Noah SOILPARM / VEGPARM / GENPARM.TBL, RUC
  VEGPARM.TBL, URBPARM.TBL, the CAM ozone files, P3's itab) with strtof, as libgfortran, instead of strtod and a
  rounding to float (src/core/parse_real.hpp); CAMtr_volume_mixing_ratio and P3's itabcoll keep double. No value of
  the shipped or reference tables rounds differently, so no result changes.

### Fixed
- Indexing outside the arrays in columns WRF itself reads outside its arrays (WRF's values there are undefined;
  defined values here, identical wherever WRF's are defined): MYNN's PBL-height and mixing-length `DO WHILE` loops
  stop at the model top; ACM2 at a mixed layer or CBL reaching the top (U3D / V3D and VCI at kte+1 read as 0);
  Kain-Fritsch and multi-scale KF with the LCL at the lowest level (a saturated one-layer source of more than 50 hPa:
  K = KLCL-1 = 0 of WRF, here the lowest two levels); Tiedtke with a cloud top at level 2 (the levels from 1; the
  [jk-1] = -1 writes are gone) and the level-0 winds of `cududv` (0, not the column buffer's bytes); YSU's PBL height
  at kpbl = 0 of the theta-li loop (the ground, 0); RRTMG SW's `jp(nlayers+1)` / `jp(0)` (model top above 191 hPa,
  every layer above 95.6 hPa); RRTM LW's Planck rows below 160 K / from 340 K and CORR1 / CORR2 below ~1 Pa (the edge
  row). None of these columns occurs in the verified cases: P1, P4, Tiedtke, ACM2, MYNN, MSKF, RRTM and adaptive runs
  of 3 steps are byte-identical.
- Start-up checks for grids the kernels would index outside their halos: e_vert >= 4 (real, WRF ideal, cppwrf_real),
  specified boundaries of at least 9 x 9 points (e_we, e_sn >= 10, WRF's smallest decomposed patch), a symmetric
  axis of at least 3 points (a narrower mirror read the other side's halo while it was written), RRTM LW with at most
  1022 layers (a fixed level array; WRF's are automatic), cppwrf_real with e_we, e_sn >= 3 and num_metgrid_levels
  >= 2; a nest's e_vert equal to its parent's, e_we - s_we and e_sn - s_sn divisible by parent_grid_ratio, and the
  nest inside its parent (the translator checked these; an INI written by hand was not).
- CUDA FP64: `diag.csv` sums in the CPU build's order (one thread per level, as the FP32 identity build), so a CUDA
  FP64 run's diag.csv equals the CPU build's; the fast FP32 build keeps the tree.
- Adaptive time step: `time_step = 0` (start_em replaces it by `starting_time_step`) stopped the translator with a
  division by zero, and `time.dt = 0` divided by zero in the model; a run resumed from a real\*4 wrfrst file whose
  XTIME rounds below the restart second (3601 s: 60.016666 min) started 1 s early and missed the next boundary time
  (the resumed clock now takes the second of the file's Times); a WRF_ALARM_SECS_TIL_NEXT_RING_01 < 0 disabled the
  history output where WRF keeps the namelist's alarm; a resumed run that ends at or before the restart time took
  one step. STEPRA, STEPBL, STEPCU and the boundary time dtbc in WRF's REAL kind (float in FP32 builds; FP64
  unchanged).
- wrfout / wrfrst / auxhist3: an empty variable attribute (stagger, units, description) is one NUL byte as WRF's
  `ext_ncd_put_var_ti_char` writes it (was 0 bytes; netCDF4-python and ncdump read both as ""). The translator gives
  WRF ideal cases the namelist's start date (Registry default 1993-03-13_12:00:00), as ideal.exe and wrf.exe date
  their files; it was always 0001-01-01_00:00:00. `cppwrf-wrf` gives a resumed run the simulation start of its
  wrfrst file (the namelist's start is the restart time there).
- A two-way parent without column physics wrote CTOPO / CTOPO2 of its t = 0 frame from the initial feedback (1 + 1 ulp
  in double precision at the 1064 fed-back points of N2) where WRF's start_domain(parent) resets them to 1
  (start_em.F:1620-1621); visible only where an `iofields_filename` puts them in a history or auxiliary stream (the
  Registry writes them to restart files only). N2 for 3 minutes with `+:h:0:ctopo,ctopo2`: both domains' wrfout
  files identical to WRF r8's.
- Fatal stops: of several codes raised in one physics call the smallest stops the run (an atomic minimum on host
  and device), not the first thread's; a decomposed run (tiles, MPI ranks) takes the smallest over its workers at
  each check (`tile::first_code`, which docs/MPI.md described but nothing called), so every worker count and layout
  stops with the same code and message as one patch. A decomposed CUDA run reads each check at once. No other
  result changes.
- CPPWRF's own restart files (format version 6; version 5 files are refused) continue the uninterrupted run also in
  the alarms and attributes of the WRF files: a run resumed from `restart_<step>.nc` wrote START_DATE and
  WRF_ALARM_SECS_TIL_NEXT_RING_55 from the restart time instead of the start of the run that wrote the file (also
  without column physics, whose start step the file did not carry); with a `restart.interval` that is not a multiple
  of `time.dt` its restart alarm counted from its first ring (5 min resumed at 2 min with 100 s and dt 60 s: 4, 6 min
  instead of 4, 5 min); the file now carries the alarm's PrevRingTime and one-shot RingTime. A resumed run with
  another `output.out_interval` or `phys.auxhist3_interval` kept the file's history / auxhist3 alarm and ignored the
  new interval (CLWRF's statistics then used the new one): the alarm now rings at the new interval from the start of
  the run that wrote the file, where CLWRF's period counts from.
- A run resumed from wrfrst files takes STEPRA / STEPBL / STEPCU / STEPFG, FCX / GCX and LANDUSE_ISICE from its own
  options as wrf.exe's phy_init and start_em do, not from the file (P1 resumed with `phys.bldt = 2`: STEPBL 1 in the
  next wrfrst file, now 2); a two-way parent writes the phy_init fields of its wrfrst file (TOPOSLPX, SLOPE, CTOPO, ...)
  instead of those of the initial feedback, which med_nest_initial of a restart does not run.
- `phys.sst_update = 1`: domain 1 with `phys.auxinput4_interval = 0` and runs of `run.run_time = 0` without the
  interval stop as WRF does (they ran without reading wrflowinp, or with a 360-minute alarm in the wrfrst files); an
  interval below 0 is refused (model and translator).
- WRF's files of a run without a namelist entry `interval_seconds` take `time.interval_seconds` or the wrfbdy interval
  (WE_JUST_D01_LBC, DTBC), not the Registry default 10800 s.
- The single-layer UCM with `use_wudapt_lcz = 0` and WUDAPT LCZ classes stops with WRF's message ("USING 10 WUDAPT LCZ
  WITHOUT URBPARM_LCZ.TBL") instead of the generic urban input error; a class beyond the table is refused after it.
- cppwrf_real stops on a `physics_suite` other than none, CONUS or tropical ("Unrecognized physics suite"), also when
  every physics option is given (unit test).
- `tools/wrf2cppwrf.py`: iofields_filename lines `-:i:-0:...` (stream 0) and lines of an unknown stream type after an
  input line (WRF keeps the stream type) are refused like the other input stream changes; a stream id such as `++0`
  is an error instead of a translator crash (translator tests).
- `cppwrf_real --precision float` computed its vectorised logf / expf with the host's libmvec (`_ZGVbN4v_logf`,
  `_ZGVbN4v_expf` imported in every x86-64 build): now with CPPWRF's port of glibc 2.41's libmvec, as the model; the
  ctest `fp32_host_libm_real` checks that cppwrf_real imports none of the float functions or their vector variants.
- `CPPWRF_RANK_DEVICES`: only the entry a rank takes must be below the number of devices it sees (a list for a node
  with more devices stopped the ranks of a smaller node; unit test). K processes or tiles on one GPU also divide the
  RRTMG batch's minimum of 2048 columns and NSSL's 1 GiB row work space by K; `run.tiles` on one GPU now divides the
  work budget among the tiles as MPI ranks do (launch sizes only, the values do not change).
- `CPPWRF_VM_DUMP` with `run.tiles` or MPI ranks stops with an error (it read past the patch's fields).
- The unit tests link `${CMAKE_DL_LIBS}` (test_glibc_mathf's dlopen on glibc < 2.34).
- A run resumed from CPPWRF's own restart file with another `restart.interval` kept the file's PrevRingTime with the
  new interval (5 steps of 60 s with 3 min, resumed from the 5-min file with 1 min: a ring every step with -60 s to
  the next one in the wrfrst files); the file now also records its interval, and another one sets the alarm as a run
  resumed from WRF's file has it (RingTime = the restart time + WRF_ALARM_SECS_TIL_NEXT_RING_51, PrevRingTime = the
  restart time). Another `phys.auxhist3_interval` with `output_diagnostics = 1` is refused there (CLWRF's sums, or the
  means just finished, belong to the file's interval; resume from the wrfrst file instead). Tests restart_resume,
  restart_alarm (resumed from the native file with 30 s and 0: the rings of WRF's rule).
- A run resumed from wrfrst files wrote STEPRA from the namelist's `radt`, not `phys.radt` (and STEPFG without grid
  nudging from the namelist's `fgdt`, not `fdda.fgdt`): the configuration's values where it has them, as ra_init /
  fg_init (test restart_resume: `phys.radt = 2`, STEPRA 2).
- The single-layer UCM with LCZ classes beyond URBPARM.TBL and FRC_URB2D 0 or missing (WPS without NUDAPT) stopped
  with the generic urban input error before WRF's message; it now stops with WRF's ("USING 10 WUDAPT LCZ WITHOUT
  URBPARM_LCZ.TBL") as for a given fraction.
- `physics_suite`: TRIM drops trailing blanks only, so `' conus'` or `'co nus'` is "Unrecognized physics suite" as in
  WRF (they were taken as CONUS); cppwrf_real checks the suite before it reads the physics options (an unknown suite
  without `sf_surface_physics` stopped on `sf_surface_physics = -1`); the translator keeps a quoted value's leading
  blanks (unit and translator tests).
- `tools/wrf2cppwrf.py`: iofields_filename lines are split as WRF's get_fieldstr (an empty field swallows the next
  `:`), the stream type of a line with a bad operation still counts, the stream id is read also on a line without a
  field list (`+:i:++0`, `+:i::tsk`: WRF's read error), and only ASCII digits are digits (`²` crashed the translator)
  (translator tests).
- `run.tiles` with `--check`: the reference run counts among the processes sharing its GPU's work budget.

## 1.2.1 (2026-11-21)

### Added
- CUDA builds with `CPPWRF_MPI`: a rank's device is chosen by its rank among the ranks of its node, not by its global
  rank: `CPPWRF_RANK_DEVICES=d0,d1,...` gives node-local rank `r` device `d[r mod n]` (an entry that is not a device
  number stops the run with an error); without it the ranks of a node spread over the visible devices
  (`r mod count`); with one visible device nothing changes. Rank 0 prints the mapping unless every rank is on
  device 0. The ranks of a node that share a device divide its work-buffer budget, and every rank sizes the column
  physics' work buffer (and NSSL's row work space) for its own patch instead of the whole domain. Results unchanged
  (test_rank_device; docs/MPI.md).

### Fixed
- Tiles (`run.tiles`) with the cumulus diagnostics (`cu_diag = 1`: Grell-Freitas, Grell-3D): convtrans_prep's
  averaging counter (module_convtrans_prep.F's SAVE stepave_count) was one for the process, so the tile threads raced
  on it and counted once per tile; at the end of an averaging period QC_CU / QI_CU / RAINCV_B took another divisor
  than in the run without tiles (with cu_rad_feedback, RRTMG's clouds and all fields after it). It is now one per
  tile thread, which gives the run without tiles (WRF's own numtiles > 1 counts once per tile; the references run one
  tile). New suite case real_a05g_r8_fp64_cpu_1h_t2x2. MPI ranks were not affected.
- `CPPWRF_KTIME=1` with tiles: the tile threads updated the kernel-time table without a lock (it could crash); the
  debug flag of `CPPWRF_VM_DUMP` was shared by the tile threads.
- The FP64 builds no longer contain glibc 2.41's float functions (src/core/glibc_mathf_host.cpp came in through the
  core library); they call the host's libm, as documented. The FP64 results are unchanged.
- `cppwrf_real --precision float` uses glibc 2.41's float functions in every x86-64 build, not only in the FP32
  builds (one `cppwrf_real` is installed into a prefix: that of the flavour installed last).
- test_glibc_mathf compared the ports with themselves (the executable's own expf ... from the core library); it now
  looks the system libm's functions up in libm.so.6. The ctest `fp32_host_libm` also rejects libmvec vector variants
  of the ported functions (none are imported).
- Noah (`sf_surface_physics = 2`) with the NLCD40 land use: IVGTYP's urban categories 23 and 25 become 24 before
  LSMINIT, as WRF's lsm_init does (the Noah tables, SNOALB with `rdmaxalb = false`, the urban model, the IVGTYP of
  the history); CPPWRF kept 23 and 25. Two-way nest feedback with NLCD40 and Noah is refused (the model keeps no
  LU_INDEX apart from the remapped IVGTYP for phy_init after the feedback).
- `cppwrf_real` stops as real.exe does (check_nml_consistency) when a nest's `sf_surface_physics`,
  `sf_sfclay_physics`, `ra_lw_physics` or `ra_sw_physics` differs from domain 1's, or its `bl_pbl_physics`,
  `cu_physics` or `gwd_opt` differs and is not 0; it wrote the files.
- The single-layer urban model stops as WRF's phy_init does with `use_wudapt_lcz = 1` when no urban point of the
  domain has an LCZ class above 3 (URBPARM_LCZ.TBL with the 3 old urban classes); it ran.
- `tools/wrf2cppwrf.py`: `iofields_filename` changes of the input stream `i:10` (wrffdda, grid_fdda) are an error as
  those of `i:0` and `i:4`; with `--format native` the model read wrffdda whole without a word.
- `phys.num_soil_layers` follows `sf_surface_physics` as WRF's set_physics_rconfigs does (5 for the slab, 4 for Noah
  and Noah-MP, 6 or 9 for RUC); without the key the slab and RUC took 4 and read the 5- or 6-layer soil fields into
  4-layer arrays. Another value is replaced, with a note (the translator writes WRF's value).
- CPPWRF's own restart files (`restart_<step>.nc`, format version 5; version 4 files are refused): a run resumed from
  one now continues the uninterrupted run bit for bit also with `bucket_mm` / `bucket_J`, `prec_acc_dt`,
  `output_diagnostics`, `grid_fdda` (the interpolation weight and the end of the nudging), the Grell-Freitas /
  Grell-3D cumulus averaging (convtrans_prep's counter), `sst_update` and `grid_fdda` at a read time (the record was
  read again), Noah-MP's CROPCAT and land-point flag, and REFL_10CM in the native snapshots. The resumed run counted
  solve_em's curr_secs2 from the restart step, as wrf.exe's run resumed from a wrfrst file does (which stays so).
- A run resumed from wrfrst files takes the history's phy_init fields (THC, LU_STATE; without column physics also
  ALBBCK, ALBEDO, ZNT, EMISS, Z0, EMBCK, MAVAIL) from the restart file, as wrf.exe does (its landuse_init runs only
  when not restarting). They came from wrfinput_d01, so a two-way nested parent whose fed-back land use differs from
  its wrfinput wrote its wrfinput values into the resumed run's wrfout and wrfrst files (and a run resumed from those
  started from them: the slab's THC).

### Changed
- `phys.sst_update = 1` needs `phys.auxinput4_interval` (WRF stops without an auxinput4 interval); the
  configuration's default was 360 minutes. The translator writes it.
- `time.interval_seconds` of the adaptive time step defaults to the wrfbdy file's interval (it was 21600 s; a value
  that differs from the file's was and is an error).

## 1.2.0 (2026-11-21)

### Added
- CPU FP32 builds (`-DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=OFF`) bit-identical to WRF v4.8.0 real\*4 (gfortran, the default real\*4 build)
  on 24 configurations, every history variable at tolerance 0 (docs/FP32_IDENTITY.md):
  - P1 and P4 (Kain-Fritsch, WSM6, RRTMG; 3 minutes with history every step, and 1 h) and P2, P3, P9 (1 h): start_em's
    base state, al and p, the lbc_fcx_gcx relaxation coefficients, Noah init (SNOALB, snow albedo, the TSLB freezing
    test), history T, WSM6's mp_wsm6_init products and moist_physics_prep_em's R_v/R_d rounded where WRF real\*4 rounds
    them (new data tar fp32id_data.tar; the 1 h references of P1, P2, P3 and P9 are earlier real\*4 runs in
    suite_data.tar).
  - Noah-MP NMP1 (1 h; the MOST resistances' four logarithms through the 4-lane logf) and Thompson P6 (3 minutes and
    1 h; thompson_init's constants, coefficients and table builders in REAL where WRF real\*4 has them, the runtime's
    rain slope and sedimentation powers scalar; new data tar fp32id2_data.tar).
  - MYNN (MYNN surface layer + MYNN-EDMF PBL + RRTMG) and the aerosol-aware Thompson C01 (mp_physics 28), 3 minutes
    and 1 h: the MYNN psi tables as the real\*4 build vectorises them (entry 0 a constant, entries 1 .. 1000 four lanes
    at a time), powf(x, 0.5) in their scalar fallback, MYNN-EDMF's plume powers through the 4-lane powf;
    thompson_init's QNWFA / QNIFA profiles and QNWFA2D emission in REAL (new data tar fp32id3_data.tar).
  - WDM6 / WDM5, Morrison with hail and with graupel, GWDO, the one-way nest N1, the two-way nest N3 with the P4
    physics, monotonic advection on N3 (MON3), Kessler, ACM2 + Pleim-Xiu, QNSE, Tiedtke, New Tiedtke, the Dudhia
    shortwave and the slab LSM, each 3 minutes and 1 h (new data tar fp32id4_data.tar): wdm6init's and
    MORR_TWO_MOMENT_INIT's folded powers and products in REAL (all their module variables compared with WRF real\*4's),
    WDM's (24.)**(.3333333) and (actr\*1.E-6)**3; the nest start (start_em's base state with max_dom > 1,
    blend_terrain, adjust_tempqv, press_adj) and the feedback (copy_fcn's average, sm121, smdsm) in REAL.
  - glibc 2.41 libmvec's 4-lane SSE4 float functions (`_ZGVbN4v_expf`, `_ZGVbN4v_logf`, `_ZGVbN4vv_powf` with Intel's
    rcpps table, `_ZGVbN4v_sinf`, `_ZGVbN4v_cosf`, `_ZGVbN4v_atanf`) ported lane by lane (src/core/libmvec_f4.hpp,
    the expf / logf / sinf / cosf tables from tools/libmvec_f4_tables.py) and called for the iterations WRF's vectorised loops give them
    (test_libmvec_f4 `all`: expf, logf, sinf, cosf and atanf over every float input, 0 differ).
- The suite's CPU FP32 backend `cpu_sp` (`tests/verify/wrf_suite.py --cpu-sp BIN`): 44 cases (`real_*_fp32_cpu`,
  `real_*_fp32_cpu_1h`) against WRF real\*4 history files at tolerance 0; each also checks its configuration against
  the reference's namelist.
- CUDA FP32 identity build, CMake option `CPPWRF_CUDA_FP32_IDENTITY` (CUDA, FP32; default OFF): the CPU FP32 build's
  results on the GPU, bit for bit. `--fmad=false --ftz=false --prec-div=true --prec-sqrt=true` in every kernel; on
  the device glibc 2.41's scalar float functions (src/core/glibc_mathf.hpp: expf, logf, powf, sinf, cosf from libm's
  FMA variants; atanf, atan2f, tanf, tanhf, log10f, asinf, acosf, sinhf, erff, tgammaf from CORE-MATH's correctly
  rounded sources), glibc's double functions as in the CUDA FP64 build, libmvec's 4-lane float functions with the CPU
  build's lane rule, and `Reducer::sum` in the CPU build's order. Proofs: tools/glibc_mathf_proof.cpp (each port
  against the system libm over every float input, 2^32 pairs plus special values for powf and atan2f) and
  tools/glibc_mathf_proof_cuda.cu (device against host, RTX 2060); test_glibc_mathf samples the scalar ports in every FP32 build. The
  suite's backend `cuda_sp_id` (`--cuda-sp-id BIN`) runs the 44 `cpu_sp` cases on the GPU (`real_*_fp32_cuda_id*`)
  against the same references at tolerance 0. Cost on an RTX 2060 (P4, 10 steps): kernel time +3 %. The default
  fast CUDA FP32 build is unchanged.

### Changed
- GPU performance, the same operations in the same order (FP64 bit-identical on the Colab G4: 338 / 338 at b2d320c):
  KWSolve's Thomas sweeps carry the neighbour level of w in a register and pi = 4 atan(1) is computed once on the
  host; an RK3 step with microphysics and lateral boundaries runs one interior calc_p_rho_phi (no second one after
  spec_bdy_final, as solve_em); the nest feedback synchronises the device only when CUDA graphs are off or at the run's last root step; the Noah
  parameter tables by device pointer instead of a by-value copy in the kernel arguments; RRTMG LW's batch kernel
  KLwLevel forms the band sums and the level fluxes in registers; the surface driver no longer zeroes u_phytmp /
  v_phytmp and KSfcPrep fills only the levels the surface layer schemes read. On the G4 the 1 h stepping times were
  unchanged within a second (P4 FP64 9 s, N3 FP64 16 -> 15 s, P4 FP32 3 s, N2 FP32 3 -> 2 s); the gains showed on an
  RTX 2060. No new benchmark: docs/PERF.md's numbers stay.
- NSSL microphysics keeps 1.1's launch (the row on the launch's second index): a launch with the row on the first
  index, tried in the same work, was 3-8x slower on the G4 (real_p4n18 1 h: 47 -> 135 s FP64, 19 -> 165 s FP32) and
  was reverted.
- FP32 results change where the FP32 builds now round as WRF real\*4 does (Added); the fast CUDA FP32 build shares
  these code paths, its suite tolerances are unchanged. FP64 results are unchanged.

### Fixed
- FP32 results no longer depend on the host's libm: they were WRF real\*4's only on a host with glibc 2.41 (Debian 13,
  where the references were made; glibc 2.40 / 2.41 replaced several float functions with CORE-MATH's correctly
  rounded ones), and an Ubuntu 24.04 build (glibc 2.39) differed from t = 0. The FP32 builds' executables (`cppwrf`,
  `cppwrf_real`; CPU, and the host code of the CUDA builds) define glibc 2.41's float functions themselves
  (src/core/glibc_mathf_host.cpp), in place of libm's for every call: expf, logf, powf, sinf, cosf, sincosf, tanf,
  atanf, atan2f, asinf, acosf, sinhf, tanhf, log10f, erff, tgammaf. Each port equals glibc 2.41's libm on every float
  input (tools/glibc_mathf_proof.cpp, also built without `-march`) and the device equals the host
  (tools/glibc_mathf_proof_cuda.cu, RTX 2060). The ctest `fp32_host_libm` checks that `cppwrf` imports none of them.
  Proven on a Colab G4 with binaries built on Ubuntu 24.04 (gcc 13.3, glibc 2.39): `cpu_sp` 44 / 44 and `cuda_sp_id`
  44 / 44 at tolerance 0.

### Verification
- CPU CI on 0bc4652 (GitHub-hosted runners, Debian 13 container, run 44860146094), all exact: suite PASS 386, FAIL 0,
  SKIP 0 (the 342 CPU FP64 checks and the 44 `cpu_sp` cases), WRF output files 42, ideal files 14, differential tests
  32 / 32, ctest 35 / 35.

## 1.1.1 (2026-11-20)

### Added
- `cppwrf_real`: TAVGSFC input (`FLAG_TAVGSFC = 1`), as real.exe uses it: the surface pressure of sfcprs2 with
  `sfcp_to_sfcp` (ez_method, Tv from TAVGSFC; module_initialize_real.F:1409-1418, 8457-8515), the SST and skin
  temperature of the inland-lake points (`ISLAKE` >= 0) and the SST repair of water points without lake information
  (`ISLAKE = -1`; :2814-2861), the slab's TMN and its terrain adjustment (module_soil_pre.F:650-686, 1043-1055).
  `use_tavg_for_tsk` stops only when neither TSK nor TAVGSFC is in the input (:607-612); its TSK = TAVGSFC is
  overwritten with SKINTEMP in the metgrid branch (:704-713), as in WRF. Verified: wrfinput / wrfbdy identical to WRF
  real.exe's (ctest real_vs_wrf_runs: V111TAV, V111TAVT with use_tavg_for_tsk, V111TS2P with sfcp_to_sfcp, V111TSLAB
  with the slab, V111TNL with ISLAKE = -1).
- `cppwrf_real`: the surface pressure from PMSL (sfcprs, module_initialize_real.F:1419-1426, 8147-8453) when the
  input has no PSFC or no SOILHGT, with the 850 / 700 / 500 hPa lapse rates, the lapse-rate formula over the lowest
  level without those levels, or TAVGSFC (ez_method); without PSFC the computed surface pressure goes into the lowest
  input level (:1436-1446). Verified: identical to WRF real.exe's (ctest real_vs_wrf_runs: V111PMS without PSFC,
  V111PMT without PSFC with TAVGSFC, V111NSH without SOILHGT). The error without enough input names FLAG_PSFC, FLAG_SOILHGT, FLAG_SLP and sfcp_to_sfcp, as
  real.exe's message.

### Fixed
- Translator: cumulus (`cu_physics`) or radiation (`ra_lw_physics` / `ra_sw_physics`) without a surface layer and a
  land surface model was translated, and `cppwrf` then stopped at its start. It is now an error at translation time
  with the model's message (PhysicsSuite's with a cumulus scheme, model.cpp's with radiation only). wrf.exe runs these
  namelists (module_physics_init.F:3316-3409 and 3414-3851 do nothing for `sf_sfclay_physics` /
  `sf_surface_physics = 0`); CPPWRF's column physics needs both schemes. Unit tests in tests/tools.

### Verification
- tests/unit/test_fatal: a land-use category beyond the VEGPARM.TBL dataset of MMINLU (a synthetic table read by
  read_noah_tables) stops the Noah LSM with REDPRM's "Warning: too many input landuse types"
  (module_sf_noahlsm.F:2436-2438), as wrf.exe stops on MODIS input whose lake category 21 stays land with
  `ISLAKE = -1` (VEGPARM.TBL lists 20 MODIS categories). The check was already in the model (src/phys/lsm_noah).

## 1.1.0 (2026-11-20)

208 commits (not counting merges) after 1.0.0, release candidate main 78e46c2; docs/RELEASE_NOTES.md has the
verified scope. New microphysics (WSM3, WSM5, WDM5, WDM6, NSSL 2-moment, P3), cumulus (BMJ, Grell-3D, multi-scale
Kain-Fritsch), PBL and surface layers (QNSE with EDKF, BouLac), the RUC land surface model, the single-layer urban
canopy model, skin SST and deep soil temperature update, monotonic and WENO advection, Noah-MP option values and
terrain options, all verified against WRF v4.8.0 real\*8 at tolerance 0 in CPU FP64 and CUDA FP64. Domain
decomposition with tiles and MPI ranks; drop-in `cppwrf-wrf` / `cppwrf-realexe` / `cppwrf-check`; packaging, the
Python package and user tools. The fixes of a code audit against WRF v4.8.0 (dropped namelist options, GPU paths,
decomposed runs, restart state, `cppwrf_real` inputs, namelist checks, nests); FP32 builds follow WRF real\*4's
single-precision arithmetic more closely; RRTMG computes in single precision in CUDA FP32 builds. Verified FP64
results are unchanged. Release checks: full CPU CI on 78e46c2 (suite PASS 342, WRF output files 42, ideal files 14,
`ctest -L diff` 32/32, ctest 33/33, all exact) and the Colab G4 GPU proof at fb158f3 (CUDA FP64 suite PASS 338 at
tolerance 0, CUDA FP32 suite 44 runs within their measured tolerances, ctest 35/35 in both CUDA builds).

### Added
- Terrain options, tier **verified**: YSU's topographic wind correction `topo_wind = 1 / 2` (start_em's CTOPO /
  CTOPO2: 1 from VAR_SSO and the terrain Laplacian, a wrfinput without VAR_SSO (GOT_VAR_SSO = 0) stops as in WRF;
  2 from VAR), the slope-dependent surface shortwave `slope_rad = 1` (TOPO_RAD_ADJ_DRVR: SWDOWN and GSW by the slope,
  its azimuth and the shadow at each surface call, SWNORM, restored at the end of the surface driver) and the
  terrain shadows `topo_shading = 1` with `shadlen` (pre_radiation_driver's toposhad at the radiation steps,
  HT_SHAD). Real data, one domain, fixed time step; topo_shading not with tiles or MPI ranks. Suite cases TW1, TW2,
  TW4 (1 h) and SR1-SR4 (5 h through sunrise) against WRF real\*8, restarted at 30 / 150 min, CPU and CUDA FP64 at
  tolerance 0; column test tests/phys/topo (radconst, toposhad and TOPO_RAD_ADJ_DRVR bit for bit with WRF's
  compiled code, including the edge search over start_em's boundary copy of HGT beyond the domain). The translator
  passes the options and stops on nests, ideal cases and adaptive time steps with them.
- WDM6 and WDM5 microphysics, `mp_physics = 16` (`hail_opt` 0 / 1) and `14` (phys/module_mp_wdm6.F,
  module_mp_wdm5.F): double-moment warm rain with the CCN, cloud and rain numbers (scalars QNCCN, QNCLOUD, QNRAIN),
  `[phys] ccn_conc` (start_em's fill when the input has no CCN, the CCN reset of the first step, the inflow value of
  flow_dep_bdy_qnn), WDM6's land-mask dependent autoconversion threshold, WRF's libmvec lanes of the vectorised
  loops, SNOWNC / GRAUPELNC / SR, the effective radii for RRTMG; real data, one domain. Tier: verified (suite cases
  D6, D6H, D6C, D5 against WRF real\*8 at tolerance 0; column driver tests/phys/mp_wdm, bit for bit with the -r8
  build's wdm6 / wdm5). Not ported (errors): `do_radar_ref = 1` with them, nests, the ideal cases, WDM6 without the
  column physics, WDM7 (26).
- Multi-scale Kain-Fritsch cumulus (cu_physics = 11, WRF's module_cu_mskf.F): MSKF_eta_PARA's scale-aware trigger
  (DX < 25 km), entrainment, dynamic adjustment time and cloud fractions (CLDFRA_DP / CLDFRA_SH, QC_CU / QI_CU in
  RRTMG: icloud_cu = 2 and icloud = 1 as check_a_mundo sets them), the momentum transport MSKF_CMT (RUCUTEN /
  RVCUTEN, staggered with add_a2c_u / add_a2c_v), cudt; aercu_opt = 0 and kf_edrates = 0 only. Column driver
  tests/phys/cu_mskf against WRF's MSKF_CPS; suite cases M4 (also restarted at 30 min), M4C5, M9 and the nest M3N
  against WRF real\*8. Tier: verified (CPU FP64 and CUDA FP64 at tolerance 0). KF-CuP (10) and the old Kain-Fritsch
  (99) are rejected by tools/wrf2cppwrf.py and the model.
- Monotonic and WENO advection: `moist_adv_opt` / `scalar_adv_opt` / `tke_adv_opt` 2 (WRF's advect_scalar_mono, the
  Smolarkiewicz flux limiter after rk_update_scalar_pd), 3 (advect_scalar_weno; theta also takes the WENO fluxes on
  the last RK stage) and 4 (advect_scalar_wenopd), and `momentum_adv_opt` 3 (advect_weno_u / _v / _w), all on the
  last RK stage as in module_em.F. Tier: verified (suite cases MO4, MOK4, MOMY, MON3, WE4, WP4, WM4, WK4, WMY, WN3
  against WRF real\*8 at tolerance 0, the WENO ones against WRF -r8 -double-8; column test tests/dyn/advection
  bit-identical with WRF's advection routines). Monotonic advection with other orders than h 5 / v 3 is an error.
- NSSL 2-moment microphysics kernel (WRF's module_mp_nssl_2mom.F, mp_physics = 18 with its defaults and 17: 2-moment
  cloud water, rain, ice, snow, graupel and hail with predicted graupel / hail volume and activated CCN):
  src/phys/mp_nssl (nssl_2mom_init's tables and module values; nssl_2mom_driver for one j row: ice nucleation,
  calcnfromq / calcnfromcuten, the adaptive two-moment sedimentation, nssl_2mom_gs, NUCOND, smallvalues, ssat,
  radardd02, calc_eff_radius; the loops gfortran vectorises with libmvec's pow take the vm:: lanes of WRF's 64-point
  gather batches). Column test tests/phys/mp_nssl (ctest test_phys_nssl) against WRF's nssl_2mom_init /
  nssl_2mom_driver of the -r8 -fdefault-double-8 build: every output bit-identical over several calls. Wired into the
  real-data model as `[phys] mp_physics = 18` (the translator maps WRF's 17 and 18 with the default nssl_\* options to
  it): QHAIL, QNDROP, QNHAIL, QNCCN, QVGRAUPEL, QVHAIL, HAILNC / HAILNCV (also Noah-MP's MP_HAIL), REFL_10CM, the
  effective radii to RRTMG, the cumulus tendencies of the rain / snow / ice / cloud water, one row per thread over
  WRF's tile i-range. Tier: verified (suite cases 48_nssl: N18, N17, N18V against WRF real\*8 of the -r8
  -fdefault-double-8 build, CPU FP64 and CUDA FP64 at tolerance 0). 19, 21, 22, non-default nssl_\* options, nests, the ideal
  cases and a decomposition in x stay errors.
- Noah-MP option values of WRF 4.8.0 (v5.1.2) beyond the defaults: dveg 1-9 (dveg 2 / 5 / 6 with the dynamic
  vegetation carbon of BiochemNatureVegMain / CarbonFluxNatureVeg), opt_crs 2, opt_btr 2 / 3, opt_runsrf / opt_runsub
  1, 2, 4, 6 (VIC), 7 (Xinanjiang), opt_sfc 2, opt_frz 2, opt_inf 2, opt_rad 1 / 2, opt_alb 1, opt_snf 2-5, opt_tbot
  1, opt_stc 2 / 3, opt_gla 2, opt_rsf 2-4, opt_tksno 2-5, opt_compact 1, opt_scf 2, opt_wetland 1 (Zhang 2022, FSAT /
  WSURF restart state), soiltstep; suite cases tests/verify/cases/57_noahmp_opts.py (NMP1, NMP4 = NMP1 with P4's
  physics over 6 h, V3 Alps snow and glacier). opt_runsrf / opt_runsub 5 and 8, opt_infdv, opt_alb 3, opt_soil 2-4,
  opt_crop, opt_irr, opt_tdrn, opt_wetland 2 and dveg 10 stay errors (the model accepted only the defaults before).
- Grell-3D ensemble cumulus (cu_physics = 5, WRF's module_cu_g3.F): G3DRV with the 3 x 3 neighbours' vertical
  motion and advective forcing (ens4 = 9), CUP_enss_3d with its closure ensemble (maxens 3, maxens2 3, maxens3 16),
  the shallow convection (ishallow = 1), clos_choice, cugd_avedx 1 / 3 (`[phys] cugd_avedx`), APR_\* /
  MASS_FLUX / XMB_SHALLOW, XF_ENS / PR_ENS (ensemble_stag = 144), K22 / KBCON / KTOP_SHALLOW and CUGD_\* in the
  restart files (as G3DRV leaves them; read back on restart), CONV_GRELL_SPREAD3D (the subsidence spreading and the
  smoothing over the neighbours, halo exchanges for patched runs), phy_cu_ten, the cumulus clouds of cu_diag = 1.
  Tier: verified (suite cases G3P8, G3P4, G3P4A3 against WRF real\*8, CPU and CUDA FP64 at tolerance 0; patch driver
  tests/phys/cu_g3 bit-identical with WRF's module_cu_g3.o on synthetic and model-dumped patches). Grell-Devenyi (93) stays an error.
- docs/FP32_ACCURACY.md "Root causes of the first-hour outliers": ACM7, MORR and SKV's FP32 excess at 1 h traced
  step by step to Kain-Fritsch deep / shallow and trigger decisions that are ties at the last bit (e.g. `TU95 >
  TV0` at 1 ulp in the first step), measured over five builds of the same code (GPU with and without FMA, CPU on
  two CPUs), perturbed starts and 24 h runs: no FP32 port defect, no output change. tools/bench/colab_fp32.sh
  --extra (GPU FP32 without FMA, CPU FP32) and --data; fp32_run.py's cases P4S / ACM7S / MORRS / SKVS, ACM7L / MORRL
  / SKVL and the perturbed-start E cases (data fp2_data.tar).
- EDKF mass-flux shallow convection of the QNSE PBL (`mfshconv = 1`, WRF's default with bl_pbl_physics = 4), tier
  **verified** (suite cases Q1M / Q4M against WRF real\*8, CPU and CUDA FP64): WRF's module_bl_mfshconvpbl.F (theta_l / r_t,
  the dry and cloudy updraft from the surface buoyancy flux with the BL89 upward length, the entrainment and
  detrainment of COMPUTE_ENTR_DETR, the explicit mass-flux transport of theta_l and r_t, the convective cloud water
  RC_MF, in the restart files) before QNSEPBL, with libmvec's pow lanes over the tile. Bit for bit with WRF's
  compiled MFSHCONVPBL in tests/phys/bl_mfshconv (ctest test_phys_bl_mfshconv). A QNSE namelist without mfshconv
  now runs WRF's default instead of stopping.
- BouLac PBL (bl_pbl_physics = 8), tier **verified**: WRF's module_bl_boulac.F (pbl_height, the length
  scales up / down of Bougeault and Lacarrere, the TKE equation and the implicit diffusion of u, v, theta, qv and qc
  with the Troen-Mahrt counter-gradient term) for one column, over the revised MM5 or the Eta surface layer, without
  the BEP urban terms; TKE_PBL, EL_PBL, EXCH_H / EXCH_M and the restart fluxes WU_TUR .. WQ_TUR as WRF writes them; no
  qi tendency (phy_bl_ten). Bit for bit with WRF's compiled routine in tests/phys/bl_boulac (ctest
  test_phys_bl_boulac) and suite cases BL1 / BL4 / BL9 against WRF real\*8 (CPU and CUDA FP64 at tolerance 0).
  Shin-Hong (bl_pbl_physics = 11) stays an error.
- QNSE PBL (bl_pbl_physics = 4) and surface layer (sf_sfclay_physics = 4), tier **verified**: WRF's
  module_bl_qnsepbl.F (MYJ's TKE scheme with the QNSE mixing length in stable layers, the QNSE stability functions
  of the exchange coefficients, the production / dissipation of TKE with libmvec's pow lanes) and module_sf_qnsesfc.F
  (QNSESFCINIT's QNSE stability-function tables, PRT0, the topographic Zilitinkevich factor, THZ0 from the surface
  heat flux over land), with mfshconv = 0 (the EDKF mass flux: the entry above); QNSESFC_SEAICE_WRAPPER stays an
  error. Bit for bit with WRF's compiled routines in
  tests/phys/bl_qnse (ctest test_phys_bl_qnse) and suite cases Q1 / Q4 against WRF real\*8 (CPU and CUDA FP64). New key `[phys] mfshconv` (default 1, as WRF's Registry).
- Verification tiers of options: `data/option_tiers.txt` lists option values merged before their whole-model WRF
  comparison as column_verified (bit-identical to WRF's Fortran in a column driver) or unverified (ported only).
  The model and cppwrf_real stop on such a value, naming option, value and tier, unless `[cppwrf] allow_unverified =
  true` (namelist.input: `&cppwrf allow_unverified = .true. /`, passed on by tools/wrf2cppwrf.py, which warns on
  them); with the switch each one is logged and the wrfout / wrfrst files get the global attribute
  `CPPWRF_UNVERIFIED_OPTIONS`. The table has no row: every option is verified, and no output byte changes. A new
  option's entry in this changelog names its tier.
- WSM3 and WSM5 microphysics, `mp_physics = 3` and `4` (phys/module_mp_wsm3.F, module_mp_wsm5.F): wsm3init /
  wsm5init, the semi-Lagrangian sedimentation, WRF's libmvec lanes of the vectorised saturation and diffusion
  loops, SNOWNC / SR, the effective radii for RRTMG (has_reqc = has_reqi = has_reqs = 1); real data. Tier:
  verified (suite cases W3 / W5 against WRF real\*8, CPU and CUDA FP64 at tolerance 0; column driver
  tests/phys/mp_wsm35, bit for bit with the -r8 build's wsm3 / wsm5). Not ported (errors): `do_radar_ref = 1` with them, the ideal cases, WSM7 (24), WSM6R (106).
- RUC land surface model, `sf_surface_physics = 3` with 6 or 9 soil levels (phys/module_sf_ruclsm.F,
  module_sf_sfcdiags_ruclsm.F): RUCLSMINIT, LSMRUC's land, snow (one- and two-layer snow), sea-ice, land-ice and
  water points, the frozen-soil and snow-melt paths, SFCDIAGS_RUCLSM; the ruclsmscheme fields (SOILT1, SMFR3D,
  KEEPFR3DFLAG, RHOSNF, SNOWFALLAC, ACRUNOFF) and QVG / QSG / QCG / TSNAV / DEW in the history and restart files;
  USGS-RUC / MODI-RUC tables; input from WRF's real.exe. **Tier verified**: suite cases RUC4 (9 levels) and RUC4J
  (MYJSFC + MYJ, 6 levels), 3 steps, 1 h and restarted at 30 min, against WRF real\*8 (CPU FP64 and CUDA FP64 at
  tolerance 0); column driver tests/phys/lsm_ruc (bit for bit with the -r8 build over six configurations). Not ported (errors): mosaic_lu /
  mosaic_soil 1, fractional_seaice 1, sst_update 1, the MYNN surface layer, nests, cppwrf_real's RUC soil levels.
- P3 microphysics with one ice category, `mp_physics = 50` (constant droplet number) and `51` (predicted droplet
  number QNCLOUD), phys/module_mp_p3.F: rime mass and volume QIR / QIB, TH_OLD / QV_OLD in the restart files, P3's
  REFL_10CM and effective radii for RRTMG; real data, one domain. Tier: verified (suite cases P3MP and P3NC against
  WRF real\*8 of the -fdefault-double-8 build; column test tests/phys/mp_p3). Milbrandt-Yau (9), P3 52 / 53, P3 with
  nests, ideal cases or `do_radar_ref = 1` stay errors.
- Betts-Miller-Janjic cumulus (cu_physics = 2, WRF's module_cu_bmj.F): BMJINIT's look-up tables and SPLINE, BMJ's
  deep and shallow convection with the cloud efficiency CLDEFI (restart field), BMJDRV with its convective clouds
  (CCLDFRA, QCCONV, QICONV, CONVCLD; restart fields), phy_cu_ten (theta and qv), advance_ppt's HTOP / HBOT, and
  the adaptive time step's cudt = 0 (check_a_mundo); gfortran's libmvec lanes of the four vectorised loops.
  **Tier verified**: suite cases P9BMJ (3 steps, 1 h, restarted, cudt 5) and P4BMJ against WRF real\*8 (CPU FP64
  and CUDA FP64 at tolerance 0); column driver tests/phys/cu_bmj (ctest test_phys_cu_bmj, label diff).
- bmj_rad_feedback (per domain, with BMJ): BMJ's clouds in the radiation (module_radiation_driver.F: QCCONV / QICONV
  added to qc / qi, CCLDFRA combined with CLDFRA); needs a microphysics scheme with cloud water and ice when the
  radiation is on. **Tier verified** (suite case P4BMJF, CPU and CUDA FP64 at tolerance 0).

- Single-layer urban canopy model, `sf_urban_physics = 1` (phys/module_sf_urban.F urban_param_init,
  urban_var_init and SUBROUTINE urban with SFCDIF_URB, called by the Noah LSM as module_sf_noahdrv.F does), with
  URBPARM.TBL or, with `use_wudapt_lcz = 1`, URBPARM_LCZ.TBL and their default options; the surface driver's urban
  10 m wind, PSIM / PSIH / GZ1OZ0, AKHS and AKMS; the UCM state, FRC_URB2D and UTYPE_URB in the wrfout / wrfrst
  files. One domain, Noah only, no restart. **Tier verified**: suite cases U4 (URBPARM.TBL) and U4L (URBPARM_LCZ.TBL),
  3 steps and 1 h against WRF real\*8 (CPU FP64 and CUDA FP64 at tolerance 0); column driver tests/phys/sf_urban
  (WRF's urban_param_init and urban of the -r8 build, 9000 point-steps per table, tolerance 0). BEP / BEP+BEM (2, 3), slucm_distributed_drag, NUDAPT morphology, the other
  table options, nests, restarts and cppwrf_real's urban input stay errors.
- Domain decomposition with divided memory, and MPI (docs/MPI.md, USER_GUIDE section 7): a domain and its nests run
  as P x Q patches, each worker holding its patch and a halo of 3 points under the domain's indices. The workers
  are tiles (`run.tiles`, as before, now also with nests) or MPI ranks: a build with `-DCPPWRF_MPI=ON` (off by
  default) under `mpirun -np N`, layout `run.ranks = PxQ` / `CPPWRF_RANKS` (default the most square with P <= Q),
  `CPPWRF_RANK_DEVICES` for the GPUs of a CUDA build. One worker writes every output file. The result has the same
  bits for every worker count and layout (CPU FP64 = one-process WRF real\*8): proved on one machine for 1 to 8
  ranks in 13 layouts on eight cases, 53 suite cases in three layouts, and up to 48 ranks against the one-process
  run; not run on several GPUs or nodes. A real-data start reads only the worker's window of wrfinput's 3-D
  variables. Results without tiles and outside `mpirun` are unchanged.
- tools/colab/colab_mpi.sh (suite cases under `mpirun` with several layouts on a Colab runtime, CPU and GPU, each
  against the WRF references and byte for byte against one rank) and tools/bench/colab_bench.sh `--scaling` (strong
  scaling next to WRF real\*8 dmpar).
- Skin SST (`sst_skin = 1`) and deep soil temperature update (`tmn_update = 1`, `lagday`) as WRF's
  module_sf_sstskin.F, module_sf_tmnupdate.F and their surface_driver calls, with the Noah LSM: SSTSK / DTW and TYR,
  TYRA, TDLY, TLAG, NYEAR, NDAY in the restart files (tmn_update resumes from wrfrst files only). Tier: verified
  (suite cases SKV, SKU, SKN against WRF real\*8, SKV also restarted at 3 h against WRF's run restarted there). The
  other land surface models, `lagday = 1` and the adaptive time step stay errors.
- Drop-in `wrf.exe` and `real.exe`: `cppwrf-wrf`, `cppwrf-realexe` and `cppwrf-check` run in a WRF run directory and
  write WRF's file names there, with rsl logs, WRF's timing lines and SUCCESS COMPLETE; `output.wrf_dir`,
  `output.wrf_timing`, `restart.native` and `cppwrf --version` for them; suite cases dropin_\*. With `restart =
  .true.`, `override_restart_timers` and `write_hist_at_0h_rst` stop with an error (WRF's resumed alarms with them
  are not ported).
- Install and packaging: `cmake --install` (bin/cppwrf-<flavour>, share/cppwrf data, tools, python, verify, docs),
  the data directory found from the binary (`CPPWRF_DATA_DIR` overrides), CPack tarballs per flavour and CUDA
  architectures, Docker and Apptainer recipes, a Spack recipe, tools/release/make_release.sh.
- Python package `cppwrf` (python/, docs/PYTHON.md): namelists (read, write, translate through tools/wrf2cppwrf.py,
  check), runs (start, progress from the rsl log, cancel, wait, typed errors), `open_wrfout` (xarray or numpy) and
  diagnostics (T2 in C, 10 m wind, wrf-python's slp, precipitation with buckets).
- User tools (docs/TOOLS.md): `cppwrf-compare` (two sets of WRF output files with the suite's comparison),
  `cppwrf-bench` (an em_quarter_ss benchmark per installed mode), `cppwrf-fit` (memory and time of a namelist from
  the bench results), bash completion.
- User documentation: docs/INSTALL.md, QUICKSTART.md, MIGRATING_FROM_WRF.md (option tables generated from the
  translator, ctest docs_options_current), FAQ.md, Turkish KURULUM.md and HIZLI_BASLANGIC.md; examples/quickstart
  through cppwrf-realexe and cppwrf-wrf; examples/selftest with the FP64 value hash.
- Repository files: issue and pull request templates, CONTRIBUTING, SECURITY and the Code of Conduct.

### Fixed
- Namelist options that changed WRF's run and were dropped or misread: `scalar_adv_opt` 0 / 2 / 3 / 4 now reaches the
  model also without the column physics (ideal cases, real runs with microphysics only; 3 / 4 advect theta with WENO
  on the last RK stage in dry runs too); a nest's `diff_6th_factor` reaches it when domain 1 has `diff_6th_opt = 0`;
  `h_sca_adv_order` / `v_sca_adv_order` different from the momentum orders on a nest is an error (it was checked on
  domain 1 only); a nest's missing `start_*` / `end_*` entry is WRF's Registry default (an error, as every per-domain
  start or end time), a nest whose `end_*` is before domain 1's stop time with `run_*` is an error (WRF stops it
  there), and without `run_*` the run length takes the Registry default for a date component the namelist leaves
  out (WRFU_TimeSet carries minutes and seconds over); `sst_update = 1` without the column physics is an error in the
  translator and the model (WRF reads wrflowinp into the history fields; CPPWRF did not). cppwrf_real stops on
  `sf_lake_physics` /= 0, `sf_ocean_physics = 2`, `seaice_albedo_opt = 2`, `seaice_snowdepth_opt = 1` and
  `seaice_thickness_opt = 1` instead of writing real.exe's LAKE_DEPTH, OM_\*, ALBSI, SNOWSI, ICEDEPTH fields as zeros.
  No verified configuration changes.
- Restarts between the radiation, PBL and cumulus calls (radt, bldt, cudt > dt): the resumed run now carries, from
  WRF's wrfrst files and CPPWRF's own restart file, the restart-stream state of the last calls that WRF carries:
  O3RAD (RRTMG; a nest's radiation reads domain 1's, so a nest whose radiation ran before domain 1's after the
  restart used zero ozone and left the uninterrupted run), HRANG, DECLIN / SOLCON (also without slope_rad), URATX,
  VRATX, TRATX, RA, RS (Noah, slab, RUC), GWDO's DTAUX3D / DTAUY3D / DUSFCG / DVSFCG, KF's SHALL and AKPBL, which
  is now KPBL of the last cumulus call as in cumulus_driver (it was the current KPBL). They were 0 in the wrfrst
  files and history of the resumed run until the next call. A wrfrst restart leaves grid%ch at 0 as WRF (it read
  Noah-MP's CH = CHXY into it); DTBC of an ideal domain grows from the start as solve_em's (it wrapped at
  interval_seconds). CPPWRF's restart file (format version 4; version 3 files are refused) also holds WW, WW_M,
  PHP and ALT, as the wrfrst file, and (one patch) the halo points of its fields as the run had them (HALO_<name>):
  the dycore fills them at fixed points of the step, so after the step's last updates they are not a copy of the
  domain's values, and a run resumed off a radiation step read them (SR1 at 245 min: one boundary column). Suite: restart chains (tests/verify/cases/66_restart_chain.py:
  D0, P4, G2, P8, NMP1, SLAB1, SR1, N3 resumed from both files against the straight run, every later wrfout frame
  and wrfrst file at tolerance 0) and SR1 resumed from its own restart file at 245 min (`real_sr1_r8_fp64_cpu_5h_nrst`). From a wrfrst file SR1 resumes
  as WRF's resumed run does: WRF's SHADOWMASK (topo_shading) is in no restart stream, so its resumed run casts no
  shadow until the next radiation call; the SR1 chain therefore checks the native resume only.
- CPPWRF's own restart file (`restart_<step>.nc`, format version 3; files of version 2 are refused, the run's
  wrfrst files still resume): it now holds the scalars of WRF's restart stream, NSTEPS (output_diagnostics' means)
  and DECLIN / SOLCON of the last radiation call (read by slope_rad's TOPO_RAD_ADJ and the urban canopy model until
  the next call: a run resumed between two radiation calls used 0), as global attributes SCALAR_<name>, and
  topo_shading's SHADOWMASK (WRF's restart stream has none: computed again at the next radiation call);
  tests/io_netcdf/test_restart.cpp checks the scalars round trip. A run resumed from that file between two
  radiation calls was not yet identical to the uninterrupted run; format version 4 (entry above) resolves it.
- The restart alarm of a run resumed from a restart file (WRF's or CPPWRF's own) with a restart interval that is not
  a multiple of the time step: the first ring is at the restart time + WRF_ALARM_SECS_TIL_NEXT_RING_51 and the later
  ones are counted from that ring's step (share/input_wrf.F, ESMF_ClockAdvance), so the wrfrst files and their alarm
  attributes are WRF's; with restart_interval = 0 the resumed run writes the one set WRF writes at that ring. CPPWRF's
  restart_<step>.nc files are format version 2 (they carry WRF_ALARM_SECS_TIL_NEXT_RING_51). New suite cases RSA
  (P4, dt 50 s, restart every 2 min, the wrfrst files compared too) and its resumed runs, CPU and CUDA FP64 at
  tolerance 0 (data port_af2_data.tar); ctest restart_alarm.
- auxinput4_interval (sst_update) and gfdda_interval_m (grid_fdda) that are not multiples of the domain's time step:
  WRF stops at the first read ("Could not find matching time in input file"); tools/wrf2cppwrf.py and the model now
  refuse them (before, the model ran on with the first record). ctest input_interval.
- WRF's clock values on the fixed time step: the physics' xtime (radiation's coszen and hour angle, grid nudging),
  julian and the year (radiation, tmn_update, Noah-MP), solve_em's curr_secs2 / curr_mins2 (buckets, prec_acc_dt,
  grid nudging), clwrf's xtime and the history files' XTIME now come from the exact clock, n times the domain's
  rational time step (a nest's: the parent's / parent_time_step_ratio), as WRF's ESMF clock gives them and as the
  adaptive time step already did. Before, they were computed from (itimestep - 1) * dt, which differs in the last
  bit past one day (XTIME = days\*1440 + seconds/60; e.g. dt 16 s with radt 10 min, from the radiation call of
  27.7 h on) and from the first steps on with a nest step that is a fraction of a second (a parent dt not divisible
  by parent_time_step_ratio). New suite cases P4D16 (30 h, dt 16 s, radt 10 min) and N3D50 (N3 with d01 dt 50 s,
  nest dt 50/3 s), CPU and CUDA FP64 at tolerance 0 (data port_af1_data.tar). Results of the suite's earlier cases
  are unchanged.
- Acoustic step count with `time_step_sound = 0`: computed in REAL as solve_em does, so in float in the FP32 build,
  as in WRF real\*4 (dx 10 km, dt 67 s: 6 steps, not 4); FP64 results unchanged (tests/unit/test_sound_steps.cpp).
- FP32 builds: WSM6, the nest interpolation (SINT, boundary slabs) and the vm math functions compute in float in
  CUDA builds, and MYNN-EDMF's DOUBLE PRECISION locals stay double, as in WRF real\*4. FP64 and CPU builds unchanged.
- RRTMG LW / SW with WSM3: WRF's "MP option 3" hydrometeor split (no F_QI, not warm_rain) on the host and CUDA
  paths.
- The whole CUDA build compiles with CUDA 12.4 (real_case's namelist / input checks without a range-for over a braced
  list).
- Python test fixtures and the self-test read the Times characters with numpy 2.3.
- The translator names CAM radiation (`ra_lw_physics` / `ra_sw_physics = 3`, module_ra_cam.F not ported) in its
  error.
- `cppwrf_real` with met_em input from other sources than the suite's GFS sets, each as module_initialize_real.F /
  input_wrf.F do it: sea ice together with an SST field (adjust_for_seaice_post took grid%tsk / grid%tsk_save the
  other way round; TSK and TSLB at the ice points differed by up to 16.4 K); land use without an inland-lake category
  (`ISLAKE = -1`: USGS 24, MODIS 20, NLCD40; lakeflag 0 and the SST repair at water points); specific humidity
  (`FLAG_SH`, SPECHUMD) and mixing ratio (`FLAG_QV`) instead of RH, and `use_sh_qv`; sfcprs2 (`sfcp_to_sfcp`, top-down
  level input) and GHT rebuilt hypsometrically where it is missing; PSFC / PMSL read only when present; the met_em
  fields real.exe copies through unchanged (CANWAT, LAKE_DEPTH, FRC_URB2D, ELVMAX, the gwd_opt 3 fields, Noah-MP's
  static fields, ...); liquid soil water SW. Checks real.exe makes: BOTTOM-TOP / WEST-EAST / SOUTH-NORTH_GRID_DIMENSION
  against the namelist (the level check read an attribute metgrid does not write and always passed), DX / DY,
  MMINLU and its category defaults, one time per met_em file, the land use and soil category counts,
  num_land_cat / num_metgrid_soil_levels, keys a namelist group does not have, a reference pressure that does not
  decrease in a column on the hybrid coordinate; met_em reads are bounds-checked. check_a_mundo's rewrites
  (`lagrange_order` 1 for few levels, `default_soiltype`, `hypsometric_opt = 2`). Existing references are identical;
  the new inputs have WRF real.exe references (ctest real_vs_wrf_runs, below). Still refused: surface pressure from
  PMSL alone (WRF's sfcprs path) and TAVGSFC.
- Namelist checks, translator and model: values `wrf.exe` runs differently are refused (`use_theta_m` other than 1,
  `km_opt = 0` with `diff_opt` /= 0, `wif_input_opt` 2 with any `mp_physics`, `spec_bdy_width` other than 5 with
  nests, `s_we` / `s_sn` / `s_vert` other than 1, a tslist file, `shadlen <= 0`, `io_form_restart` other than 2 and
  `sf_urban_physics` with `restart = .true.`); check_a_mundo's derivations are applied (`num_soil_layers` from domain
  1's land surface model, `icloud = 1` on every domain when one runs MSKF, `cu_diag`, Registry defaults of
  `interval_seconds`, `e_vert` and the start date); `sf_surface_physics = 0` with a surface layer or PBL scheme is an
  error, as the model stops there. wrfout / wrfrst global attributes as WRF writes them (d01's PARENT_ID /
  PARENT_GRID_RATIO, MMINLU, WRF_ALARM_SECS_TIL_NEXT_RING_55 by whole clock seconds, the Noah-MP OPT_\* of INI runs)
  and the stream contents of `iofields` files and auxiliary streams; WRF references for these namelists (files test
  the output metadata and iofields regression cases).
- Nests: the parent's phy_init runs again after the feedback at its first step, as start_em does (landuse_init,
  TSK_SAVE, XICEM, SNOALB from the fed-back land use; suite case N3F1); the parent's and the nest's scalars are paired
  by name in med_nest_force / med_nest_feedback (tke and MYNN's qke_adv with per-domain `km_opt`; suite case N3M);
  per-domain physics WRF does not run are refused by the model and the translator.
- Decomposed runs (tiles, MPI ranks): the scalars' halo exchanged after spec_bdy_final, as solve_em; the periodic
  wrap of a direction of 6 or 7 points in two patches (ctest tiles_wrap); `diff_opt = 2` stresses at the halo point
  beyond a symmetric side; the base state's halos after a start from a wrfrst file filled as start_em does.
- GPU and kernel paths: MSKF's out-of-range levels and `NINT` (gfortran's on x86-64, also on the device); WENO
  weights, eps and fluxes in double as WRF's DOUBLE PRECISION locals; NSSL over the worker's rows with a bounded work
  space; RRTMG LW / SW with `icloud = 0` take a clear column also when `bmj_rad_feedback` set CLDFRA (suite case
  P4BMJFI0); the radiation's boundary-layer clouds without QI (CPU and CUDA as WRF); Thompson's ice fall speed folded
  as gfortran folds it on the device too; MYNN's ktop_plume initialised; coherent loads for the arrays an RRTMG batch
  kernel writes before it reads them; BouLac's and the TKE kernels' column arrays sized and checked by the level
  count; WSM5's and the urban table's set-up through the model's libm on the host.
- FP32 builds follow WRF real\*4 more closely: the RRTMG LW / SW tables as WRF real\*4 builds them, Thompson's
  REAL(KIND=R8SIZE) tables and DOUBLE PRECISION process rates in double, MSKF's momentum transport in REAL(r8), P3's
  double temporaries, WSM / WDM rgmma in single precision, grid%julian from the double day of year and the CLWRF trace
  gases in double, and WRF real\*4's single-precision constants and products (small_step's cof, sfclayrev's 1./1.1,
  x**2.0, NSSL's dgam, Noah-MP groundwater, RRTMG SW heatfac). RRTMG (`rb`), WSM6's literals, the nest SINT and the
  `vm` atan / sin / cos / log10 are single precision in CPU FP32 builds too. FP64 output is unchanged; the GPU FP32
  values of the suite moved (docs/FP32_ACCURACY.md, section 1.1.0).

### Performance
- RRTMG LW / SW (and the radiation driver's RRTMG paths, Dudhia SW) compute in single precision in CUDA FP32 builds:
  RRTMG's real kind `rb` (src/phys/ra_rrtmg_common/parkind.hpp) is float there, as in WRF real\*4, and double
  in CUDA FP64 and in every CPU build, whose results are unchanged (CUDA FP64 at tolerance 0, CPU FP32
  byte-identical). RRTM LW stays double. GPU FP32 output bytes change; its distance from WRF real\*8 stays at WRF
  real\*4's (P4 72 h, N3 24 h). GPU FP32 on the Colab G4: P4 72 h 2.0x, N3 24 h 1.65x faster than the GPU FP32
  build with RRTMG in double precision (the commit before this change).
- GPU memory: the column arrays of Tiedtke, New Tiedtke, Grell-Freitas-Li and GWDO (FP32 and FP64) and of
  Kain-Fritsch and MYJ (FP64) live in the column work buffer instead of the kernels' stack frames, which CUDA
  reserves for every thread the GPU can hold. The frames of 20-80 KB per thread are gone; the largest left is
  YSU's / Noah's (11-12 KB in FP64). A 1 h run on 120 x 90 x 45 peaks 4.7-15 GB lower on an RTX PRO 6000 with these
  schemes (WRF's CONUS suite in FP64: 20.7 -> 8.7 GB) and 1.1-3.1 GB lower on an L4; every verified suite fits a
  6 GB GPU in FP32 and FP64 (docs/USER_GUIDE.md "GPU memory" has the minimum per suite, docs/PERF.md the tables).
  The moved kernels are up to 11 % (FP64) and 30 % (FP32) slower on the RTX PRO 6000; the steps of Grell-Freitas
  and Tiedtke runs 3-7 %. Results are unchanged: CUDA FP64 at tolerance 0, FP32 byte-identical.
- `CPPWRF_DEVICE_MEMORY_MIB=N`: the work buffers (column physics, RRTMG) are sized as on a device of N MiB.
- tools/colab/colab_run.sh `--base REV` (both builds in one session: times, memory, kernel times, outputs byte for
  byte) and `--device-mib N` (the runs see N MiB of free device memory).

### Changed
- Tiles no longer write `output.dir.tileN` copies: tile 0 writes the run's files from gathered fields.
- An MPI run prints the peak host memory of the writer, of the largest other rank and of all ranks.
- The CUDA build needs CUDA 12.1 or later and a GPU of compute capability 7.0 or later: the batched launches pass
  kernel parameters above 4 KB. CMake stops on an older CUDA with that reason.

### Verification
- New suite cases against WRF v4.8.0 real\*8 (tests/verify/cases/69_coverage.py, data port_cov1_data.tar and
  port_cov1b_data.tar; 3 steps and 1 h on the CPU, 1 h on the GPU, every variable at tolerance 0) for option values
  that had no suite case: RRTMG `cldovrlp` 1, 3, 4 (with `idcor` 1) and 5 (OVL1, OVL3, OVL4I, OVL5), `icloud` 0
  (ICL0), `diff_6th_opt` 1 (D6O1), `km_opt` 3 with `diff_opt` 1 (KM3H), `tke_adv_opt` 0 with `km_opt` 2 (TKA0),
  `moist_adv_opt` / `scalar_adv_opt` 0 (ADV0) and `bl_mynn_cloudpdf` -1 / -2 (MPDFM1, MPDFM2). `km_opt` 3 with
  `diff_opt` 2 (KM3) is compared over two steps only: on this 15 km domain WRF itself blows up in the third step
  (NaN in every field, which wrf.exe does not stop on); CPPWRF is identical up to that point and then stops with its
  non-finite check. All verified tier.
- Verification coverage (docs/STATUS.md): the audit's order check (serial reversed and i-outer launch order against
  the OpenMP run) and the pattern-initialised, bounds-checked build on the configurations whose inputs were not on
  a local Linux host, and an NVIDIA compute-sanitizer pass (memcheck, racecheck, initcheck, synccheck; FP64 and FP32)
  over P4, MYNN, Thompson, Morrison, RRTMG, the two-way nest, a 2x2 tiled run and an ideal case.

### Tools and documentation
- The CPU FP64 suite on free GitHub-hosted runners (docs/USER_GUIDE.md, "The CPU Suite on GitHub"): the reference
  data (the tars of tests/verify/vm_data.txt) are public release assets of github.com/Xassemblianist/cppwrf-data,
  whose workflow suite.yml runs wrf_suite.py's CPU cases, the output files tests, the ideal files test, the
  differential and ctest tests, the translator tests and the comparators' self-test in a Debian 13 container, a
  gate failing unless every expected case PASSed. tools/ci/ci_submit.sh runs it for any local commit (a git bundle
  of the commits origin/main lacks) and prints suite_status.sh's summary; .github/workflows/wrf_suite.yml runs it on
  every push to main. Its workflow wrfref.yml builds WRF v4.8.0 as the references were built (wrf.exe with the Intel
  vector log / log10 of tests/phys/libmvec_intel.cpp preloaded) and makes WRF references or runs existing ones again
  (R1 1 h reproduced byte for byte on an AMD runner). Colab (tools/colab) stays the other way, and the one for GPU
  runs.
- `cppwrf-post` (docs/POST.md): forecaster fields from wrfout files with wrf-python's methods (ported to numpy,
  identical to wrf-python on single precision files), written as CF-1.8 NetCDF and / or GRIB2 (Lambert, polar
  stereographic, Mercator and latitude-longitude grids; WMO parameters; simple packing, JPEG 2000 / CCSDS through
  ecCodes); a post.yaml / post.ini configuration.
- `cppwrf-verify-obs` (docs/VERIFY_OBS.md): a run against surface observations (IEM METARs, NCEI ISD or a CSV
  file), with continuous, wind and precipitation contingency scores per lead time and station, SVG plots, a
  Markdown summary, and the comparison of two runs.
- docs/FP32_ACCURACY.md: how close GPU FP32 is to WRF real\*8 compared with stock WRF real\*4 (R = FP32's difference /
  WRF real\*4's, measured on eleven domains at 1 h and over 24 h / 72 h), its method and when to use FP32 or FP64.
- tools/verify/fp32_accuracy.py: max |d|, RMSE, relative L2 and bias of any two sets of wrfout files per frame and
  variable (surface fields, accumulated and hourly rain with category scores, 3-D state, hydrometeors), and the report
  of the ratio between pairs with growth figures (SVG).
- tools/bench/colab_fp32.sh (with fp32_body.sh, fp32_gpu.sh, fp32_run.py): the study on one Colab runtime: WRF
  v4.8.0 real\*4 and real\*8 built from the release source, CPPWRF CUDA FP32 and FP64, twelve configurations
  (1 h; 24 h and 72 h from the suite's long reference inputs), statistics on the runtime.
- The FP32 cases real_acm7_fp32_1h, real_morr_fp32_1h and real_skv_fp32_1h have measured tolerances (about 3x the
  values of the study); real_skv_fp32_1h no longer lists TSK, which tests/verify/compare_real.py does not compare.
- FP32 tolerances of ACM7 (W) and Q4 (U, QV) re-measured on the Colab G4 at fb158f3, after the FP32 fixes above, and
  set to about 3x the measured values (W 3.0e-2; U 6.5e-4, QV 5.6e-4).
- Suite cases for the nest and radiation fixes against WRF v4.8.0 real\*8: P4BMJFI0 (P4BMJF with `icloud = 0`, CPU
  and CUDA FP64), N3F1 (d02 land use differing at the fed-back points) and N3M (MYNN on the two-way nest with
  `km_opt` 4 / 2). N3M's reference is from WRF-4.8.0-r8d8 (`-fdefault-real-8 -fdefault-double-8`), as every MYNN
  case: the stock `-r8` build computes MYNN's DOUBLE PRECISION locals in real\*16.
- CUDA FP64 twins of the CPU FP64 cases (tolerance 0): the Noah-MP option cases, the terrain cases TW2, SR2, SR3,
  NSSL's N17, the advection, P3, urban, Morrison, Grell-3D, FDDA, skin SST, ACM2 and BouLac cases added since 1.0.0.
- ctest real_vs_wrf_runs: `cppwrf_real` against WRF real.exe on 14 runs (plain P1 met_em, `lagrange_order` 1,
  `default_soiltype`, VAR_SSO input, and ten met_em input variants: sea ice with SST, `ISLAKE = -1`, specific
  humidity with `use_sh_qv` false and true, no GHT, top-down levels, `sfcp_to_sfcp`, pass-through fields, soil
  water). For `ISLAKE = -1` WRF's wrf.exe stops on that artificial input ("too many input landuse types"), so only
  real.exe's output is compared. tests/verify/ctest_data.txt names the data tars of the ctest tests.

## 1.0.0

The first release: a C++20 / CUDA port of WRF-ARW v4.8.0 whose CPU FP64 and GPU FP64 output is bit-identical to WRF
v4.8.0 real\*8 for every verified configuration. The release notes ([docs/RELEASE_NOTES.md](docs/RELEASE_NOTES.md))
give the exact verified scope.

### Model
- Dynamical core: RK3 split-explicit time integration with acoustic substeps, hybrid vertical coordinate
  (`hybrid_opt` 0 / 2), `hypsometric_opt` 1 / 2, map projections (Lambert, Mercator, polar stereographic), terrain,
  Coriolis and curvature terms; 5th / 6th-order horizontal and 3rd / 4th-order vertical advection, positive-definite
  moisture, scalar and TKE advection; specified, open, periodic and symmetric lateral boundaries; `w_damping`,
  `damp_opt` 1-3; the adaptive time step for single-domain real-data runs.
- Diffusion: `diff_opt` 1 and 2 with `km_opt` 1-4 (constant K, 1.5-order TKE, 3-D and 2-D Smagorinsky),
  6th-order diffusion (`diff_6th_opt` 1, 2).
- Microphysics: Kessler (1), WSM6 (6), Thompson (8), Morrison two-moment (10, `morr_rimed_ice` 0 / 1),
  aerosol-aware Thompson (28); radar reflectivity (`do_radar_ref`).
- Cumulus: Kain-Fritsch (1), Grell-Freitas-Li (3), Tiedtke (6), New Tiedtke (16); cumulus clouds in the radiation
  (`cu_rad_feedback`).
- PBL and surface layer: YSU (1), MYJ (2), MYNN-EDMF (5) with its options, ACM2 (7); revised MM5 (1), Eta (2),
  MYNN (5) and Pleim-Xiu (7) surface layers; fog deposition (`grav_settling`); gravity wave drag (`gwd_opt` 1).
- Land surface: 5-layer thermal diffusion (1), Noah (2), Noah-MP v5.1.2 (4, default options); fractional sea ice,
  SST update (`sst_update`, wrflowinp).
- Radiation: RRTMG LW and SW (4), RRTM LW (1), Dudhia SW (1); McICA (`cldovrlp` 0-5), CAM ozone and greenhouse
  gases.
- Nests: static one-way and two-way nests (feedback, smoothing, terrain blending), several nests and nests in nests.
- Four-dimensional data assimilation: grid analysis nudging (`grid_fdda = 1`, wrffdda_d0N).
- Tiles: one domain as P x Q tiles (`run.tiles`) with the same bits as without tiles.
- Diagnostics: accumulation buckets (`bucket_mm`, `bucket_J`), precipitation windows (`prec_acc_dt`),
  `output_diagnostics` (auxhist3).
- Pre-processing: `cppwrf_real` (WRF's real.exe: wrfinput, wrfbdy, wrflowinp from WPS met_em files) and the port of
  WRF's ideal.exe for `em_hill2d_x`, `em_quarter_ss`, `em_squall2d_x/y`, `em_grav2d_x`.
- I/O: WRF's wrfout, wrfrst and auxhist3 NetCDF files (the WRF v4.8.0 I/O schema, `iofields_filename`, file names,
  frames per file, NetCDF classic), NetCDF-4 compression on host threads with the same bytes as HDF5's filter;
  restarts from WRF's or CPPWRF's restart files; CPPWRF's own restart files record the format version, the commit
  and the options.
- Backends: OpenMP CPU and CUDA GPU from one source, FP64 and FP32; on the GPU, CUDA graphs for the time step.

### Tools
- `tools/wrf2cppwrf.py`: WRF `namelist.input` to CPPWRF configuration, with `physics_suite`, WRF's check_a_mundo
  resets and an error for every option without a port and every unknown key.
- `examples/quickstart/run.sh`: GFS -> WPS -> cppwrf_real -> cppwrf -> wrfout with WRF's default domains and namelist.
- Verification: `tests/verify/wrf_suite.py` (model runs against WRF at tolerance 0), the WRF output files tests,
  the differential tests against WRF's compiled Fortran (`ctest -L diff`), unit tests, and the Colab / Google Cloud
  drivers in `tools/colab` and `tools/gcp`; `tools/bench` (the benchmark against WRF v4.8.0 in docs/PERF.md).

### Not included
MPI runs, moving nests, vertical nest refinement, ndown.exe, I/O forms other than NetCDF, and the schemes and options
listed in docs/USER_GUIDE.md ("Rejected Options and Why"); each is rejected with an error.
