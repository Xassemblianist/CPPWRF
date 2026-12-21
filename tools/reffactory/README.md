# Reference factory

Run from the source root. Python 3.11+ is required, with PyYAML for batches. On the CPPWRFQ workstation
prefix each invocation with `~/cppwrf_scratch/bin/gate`. No local WRF build or run is involved.

```bash
python3 -m tools.reffactory --base P4 --set physics.bl_pbl_physics=2 \
  --set physics.sf_sfclay_physics=2 --builds cpu_dp,cpu_sp
python3 -m tools.reffactory --yaml tools/reffactory/examples.yaml --preview test_out/reffactory
```

The first command prints a plan. `--spec` is an alias for `--yaml`. The second also saves namelists, reference lines and importable case
modules in a **new** directory outside the active registry. No credentials or reference archives are needed.
The three [examples](examples.yaml) exercise MYJ with MYJSFC, WENO moisture transport and a seven-minute
radiation interval. They demonstrate the workflow and make no new verification claims.

## Inputs and limits

* `base` selects a P1–P9 one-hour suite reference. P5, P7 and P8 need `builds: cpu_dp` because
  there is no matching one-hour CPU FP32 base. P3 uses the FP64 CUDA reference for FP64.
* `set` accepts a mapping of WRF `section.key` to a numeric or logical scalar, or a list of
  `section.key=value` strings. Groups include physics, dynamics, noah_mp, stoch (FP32) and dfi_control (FP64). CLI logical
  values use `.true.` and `.false.`. The translator must accept the variant and produce an effective
  configuration change. Check its generated overrides, particularly when changing multiple related options.
* `name` is an optional unique case tag of 2–32 letters and digits starting with a letter. The default
  is derived from the base, settings and DP choice. Use a fresh name when changing the requested builds.
* `builds` is a list or comma-separated string, default `cpu_dp,cpu_sp`. FP64 includes cuda_dp.
  The registry derives cuda_sp_id from cpu_sp. Every comparison is at tolerance zero.
  `dp` / `--dp` accepts auto, r8 or r8d8. Auto selects r8d8 for the DOUBLE PRECISION paths in
  [PHYSICS_SUITE.md](../../docs/PHYSICS_SUITE.md) including Thompson, MYNN, radar and WENO.
  Check the choice for new schemes. FP32 always uses r4.
* The planner reads each build's normalized suite namelist in `bases/`. P1–P3, P4 and P9
  share identical FP32 and FP64 snapshots. P6 has separate files. N3 FP32 uses its three-step
  snapshot with the same time overrides as the long run. When variants differ, the preview
  writes `run_NAME_FLAVOR.input` for each. Finish compares each parsed reference to its own preview.
  BP4 is approximate and preview only. G2 FP32 lacks trusted input digests and remains
  preview only even with a matching external namelist.
  Unreviewed external snapshots are rejected. The factory always emits the repository copy.
* BP4 selects the BEP inputs and G2 the gravity wave drag inputs. Only BP4 accepts
  urban physics, fixed at mode 2. P4 lacks the prepared urban inputs. U4 and BM4 are unsupported.
  Tiling is unavailable for BEP, lightning and observation nudging. For FP32 ideal cases,
  `em_quarter_ss` and `em_squall2d_x` use the suite's FP32 parity prep scripts, namelists, sounding
  and build-specific history conventions. The squall requires the non-nesting executable.
* Forecasts default to one hour with ten-minute history. P8 alone accepts
  `time_control.run_seconds: 600` for a ten-minute straight run. `domains.use_adaptive_time_step` selects a
  time-based history alarm. `run.tiles: 2x2` affects CPPWRF alone. `time_control.restart_interval: 30`
  requests a suite restart at 1800 s. Adaptive, lightning option 2, BP4, IEVA and observation nudging
  (every cadence) restarts use WRF references resumed at 1800 s. Omit explicit
  `time_control.history_interval` for these restarts because the runner uses seconds for overlap.
  Adaptive stepping requires `step_to_output_time=.true.` (default). Adaptive restarts retain the
  second history file starting at 00:40:00. The other runs merge history into the initial file.
* Give DFI both stop timestamps through the individual `dfi_control.dfi_bckstop_*` and
  `dfi_control.dfi_fwdstop_*` settings. For P4 observation nudging set top-level
  `observations: tests/data/obs/OBS_DOMAIN101_P4` and positive max_obs, obs_rinxy, obs_twindo and
  fdda_end under fdda. For TS1 stations use untiled `builds: cpu_dp` and set `output.tslist: tests/data/tslist/tslist_p4_latlon`
  and `domains.max_ts_locs: 8`. The workflow copies the selected asset into the reference.
  Finish requires the six in-domain stations (ank, ayt, ist, erz, tzx, izm), each with
  d01 outputs TS, UU, VV, WW, PH, TH, QV and PR. Cairo lies outside P4.
* Use top-level `compare: [QNRAIN, QNICE]` for additional zero-tolerance history fields.
  This emits `suite.require_vars` so missing comparisons fail. Only straight, single-domain,
  zero-tolerance cases support explicit comparisons. Radar, NWP, lightning and DFI add their own fields. For NWP set `time_control.history_interval: 10`
  so WRF can compute its diagnostic reset period. The factory zeros the additive seconds component.
  FP32 NWP requires MP6. Adaptive NWP with default or explicit `max_time_step=-1` is blocked
  pending the AUD model fix. Grell-3D with `clos_choice=16` is undefined in WRF and rejected.
* N3 (two domains) and N3T (three in a chain) are **preview only**. For Registry options
  with max_domains entries, provide one value to repeat or one per domain, comma-separated.
  Single-entry options stay scalar. Vortex following requires a specialized WRF build.
  Sibling inputs and moving restarts are unsupported.
* The factory rejects ideal restarts, Shin-Hong (patched builds and split references),
  GSL drag (special inputs and split references) and SF1/SF1S (resumed surface analysis).
* Top-level `preview_guard` accepts U87 (IEVA with moisture WENO), U89 (MYNN with fractional
  sea ice) or U90 (MYNN with Lin). Only the exact single expected translator refusal permits
  the preview. Any batch containing a restricted plan rejects dispatch and finish.
* MYNNM0, GFC2, G3C2 and MPLIM01 carry an “activation unconfirmed” restriction.
  This also applies to overrides of `bl_mynn_edmf_mom=0`, `clos_choice=2` or `mp_tend_lim=0.01`
  under other names. Keep these previews out of registration and verified tables until
  a targeted mutant changes the comparison result and the restriction is reviewed.
* Coefficient sensitivity remains unconfirmed for four plans. After an exact FP64
  match, reuse the same inputs and reference and revert just one CPPWRF setting
  per run. For CS20 change `dyn.c_s` from 0.20 to 0.25, for CK10 change
  `dyn.c_k` from 0.10 to 0.15, for G2NH0 enable `dyn.gwd_if_nonhyd`, and for
  G2DX1 change `dyn.gwd_dx_factor` from 1 to 2. Record the first differing
  comparison field and post-initial timestamp for each completed mutant.
  A rejected run, nonzero drag alone or an unchanged comparison leaves the
  corresponding option unproved.
* Review model guards, table availability, initialization and actual activation separately.
  A successful dry run establishes no parity or runtime support. See DATA_ACTIVE in
  tools/verified_options.py for mutation requirements.

## Dispatch, finish and verification

1. Review the dry run. Add `--go` without `--preview` to submit one batch to
   Xassemblianist/cppwrf-data, wrfref.yml on refs-github. It uses the workflow's default CPPWRF
   source, data-v1 base assets, portable outputs and no restart jobs. Save the printed resume command. Replace `SPEC.yaml` and
   `DATA_CHECKOUT` with the original paths when shown.
   The tag is unique per dispatch. There is no polling. Use the successful workflow's tag.
2. Run the same command with `--finish rf-…` to preview just the finish phase. Add `--go` to install
   and publish. This needs authenticated gh with release write access, netCDF4, numpy, GNU split,
   a trusted cppwrf-data checkout at `~/cppwrf_scratch/cppwrf-data` (or `--data-repo PATH`),
   the shared scratch locks directory and space for archives, unpacked files and parts.
   Use a clean worktree and keep the spec unchanged. Finishes lock the worktree directory
   and save originals under `~/cppwrf_scratch/locks/rf-worktree-…` with repository-relative
   paths. Generators write to private copies. Each metadata file is flushed and
   synced before atomic installation, including during rollback. The whole batch
   can still be interrupted. Keep other editors and generators idle. Rollback leaves detected concurrent edits
   in place. After a crash, compare the printed backup with the worktree before restoring
   files or removing newly created case and reference files.
3. The finish phase uses ci/stage_port_refs.py to check part order and MD5s, unpack portable assets,
   and pack tools/colab/stage_data.py --whole output into 512 MiB parts. Between unpacking
   and packing, the factory copies direct relative links to regular files within the extracted
   archive, including ideal inputs from sibling base directories. Every history and restart file
   needs manifest coverage. Finish checks the grid and staggered winds, restart timestamps,
   history physics attributes and every history frame's Times and XTIME against the run clock.
   Every history file needs DT, START_DATE and SIMULATION_START_DATE matching the planned
   timestep and run origin, a WRF title and floating-point variables matching the build precision.
   Finish rejects masked or nonfinite numeric values and checks core state fields, including
   the first C1F coefficient of 1 in real inputs.
   For real cases it checks wrfinput and wrfbdy inventories, soil and land-use categories,
   the initial date and each boundary interval. Input GWD_OPT and SF_SURFACE_PHYSICS
   must match the plan, allowing Noah and Noah-MP inputs interchangeably.
   G2 requires ELVMAX = HGT + 3 VAR with positive VAR and ELVMAX above 50 m in at least
   one common column. Prep adds DUSFCG and DVSFCG to the G2 history list. Each history
   needs both fields and nonzero stress in at least one component after initialization.
   Staging and archive inspection require the base-specific SHA-256 in
   [inputs.sha256](inputs.sha256) for wrfinput_d01 and, for real cases, wrfbdy_d01.
   Real pins come from data-v1 suite_data and port_g01_data member scans, the
   fp32id_data inventory in tools/verify/verify_data.tsv and the fp32id2_data archive.
   Ideal pins come from the FP32 parity base_QSSR4 and base_SQXR4 reference inputs.
   Review replacements against the original base assets independently of the candidate.
   Packed NetCDF inputs and outputs must match
   their staged SHA-256 digests. Finish replaces matching parsed
   namelists with the reviewed preview so remote comments stay out. It reads the split archive,
   checks the file list against the expected run directories, required inputs and reviewed tables,
   and rejects links, extra files and non-anonymous headers (UID and GID must be zero with empty names).
   Missing scheme tables block publication. RRTMG longwave and shortwave tables must match
   the run precision. MP28 requires CCN_ACTIVATE.BIN. Noah requires GENPARM.TBL,
   SOILPARM.TBL and VEGPARM.TBL in addition to LANDUSE.TBL.
   It checks packed namelists against preview bytes, observation and station lists against
   repository files, and tables and soundings against [ancillary.sha256](ancillary.sha256).
   The digests cover local WRF 4.8.0 run tables and ideal soundings, P4 suite tables,
   FP32 Thompson tables and suite myoutfields variants. When configured, myoutfields.txt must
   match the source run with the G2 additions above. FP64 P5 and P6 share one variant, FP64 P9 has its own, and the other
   configured runs use the standard list. Review any new version against a
   trusted source before adding its SHA-256. Model outputs and binary model inputs still
   rely on the trusted workflow for content privacy. The factory checks case_data.derive,
   records DATA and vm_data.txt, saves the reference lines, adds GPU pending rows to data/claims.tsv,
   and regenerates verified_combos, verified_options and claims. It downloads live data-v3 metadata
   under data-v1.lock then data-v3.lock. It checks matching archive sets, contiguous parts,
   sizes, counts and single-part digest agreement, refuses duplicate tars, uploads new parts without clobber,
   rechecks the baseline and publishes INDEX.tsv.gz, TARS.txt and SHA256SUMS in that order.
   Before replacing metadata it saves the original bytes and candidates under the printed
   `rf-backup-…` key in the shared locks directory. Each original release asset is renamed by
   ID with that suffix before uploading the replacement without clobber. The factory checks
   intermediate states and reads all three back. A local error rolls back generated edits.
   GitHub updates are non-atomic and an asset can be briefly absent.
4. The shared `locks/rf-pending` file records the backup key before metadata changes.
   The factory syncs backup files, the marker and their directories before renaming live assets.
   Recovery validates both metadata sets and their shared baseline before restoring any files.
   The marker blocks new publications until publication or recovery passes read-back. On interruption,
   compare the live files with the backup's `live/` originals and candidates.
   To restore the originals use `python3 -m tools.reffactory.recover rf-backup-… --go` with the
   printed key. Recovery takes both locks, checks all three assets first, preserves failed
   candidates, restores missing or matching replacements and verifies the bytes. It refuses
   unrelated edits. Reconcile those manually. If recovery is interrupted, repeat it with the
   same key. The full `--go` flag is required. Retain backups and inspect unregistered parts
   before retrying, since recovery leaves the parts in place.
5. Review and commit the candidate on your task branch, then use the printed `tools/ci/ci_submit.sh`
   command for the CPU cases. Verify the listed GPU cases separately on approved hardware.
   Keep candidate tables off main until the proofs pass. Remove the GPU pending row after GPU proof
   and rerun `python3 tools/claims.py`. No CI job, commit or push is automatic.

Offline tests require netCDF4 and numpy. Set `REFFACTORY_TEST_TABLES` to a local WRF run directory
to exercise the workflow fixture with real P4 tables and CCN_ACTIVATE.BIN.
For the offline unit test use `~/cppwrf_scratch/bin/gate python3 -m unittest discover -s tests/tools -p test_reffactory.py`.
