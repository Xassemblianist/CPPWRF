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
* The offline template is the normalized `run_P4_r8/namelist.input` from suite_data.tar. The other
  P-series selectors come from configs/real_p*_r8.ini. The tool translates both base and variant
  with wrf2cppwrf and applies the difference to the suite case. The remote runner edits the actual
  base namelist. A difference from the preview when parsed stops publication.
* BP4 selects the BEP inputs and G2 the gravity wave drag inputs. For FP32 ideal cases,
  `em_quarter_ss` and `em_squall2d_x` use the suite's FP32 parity prep scripts, namelists, sounding
  and build-specific history conventions. The squall requires the non-nesting executable.
* Forecasts last one hour with ten-minute history. `domains.use_adaptive_time_step` selects a
  time-based history alarm. `run.tiles: 2x2` affects CPPWRF alone. `time_control.restart_interval: 30`
  requests a suite restart at 1800 s. Adaptive and lightning option 2 restarts use a matching
  segmented WRF reference because CFL maxima and reflectivity respectively are lost at restart.
* Give DFI both stop timestamps through the individual `dfi_control.dfi_bckstop_*` and
  `dfi_control.dfi_fwdstop_*` settings. For P4 observation nudging set top-level
  `observations: tests/data/obs/OBS_DOMAIN101_P4` and positive max_obs, obs_rinxy, obs_twindo and
  fdda_end under fdda. For TS1 stations set `output.tslist: tests/data/tslist/tslist_p4_latlon`
  and `domains.max_ts_locs: 8`. The workflow copies the selected asset into the reference.
* Use top-level `compare: [QNRAIN, QNICE]` for additional zero-tolerance history fields.
  Radar, NWP, lightning and DFI add their own fields. For NWP set `time_control.history_interval: 10`
  so WRF can compute its diagnostic reset period. The factory zeros the additive seconds component.
* N3 (two domains) and N3T (three in a chain) are **preview only**. They reconstruct geometry
  from the suite, repeat scalar physics selectors, and accept a per-domain cu_physics vector.
  Real base namelist snapshots are still needed for exact publication checks. Vortex following
  also requires a specialized WRF build. Sibling inputs and moving restarts are unsupported.
* Top-level `preview_guard` accepts U87 (IEVA with moisture WENO), U89 (MYNN with fractional
  sea ice) or U90 (MYNN with Lin). Only the exact single expected translator refusal permits
  the preview. Any batch containing a restricted plan rejects dispatch and finish.
* Review model guards, table availability, initialization and actual activation separately.
  A successful dry run establishes no parity or runtime support. See DATA_ACTIVE in
  tools/verified_options.py for mutation requirements.

## Dispatch, finish and verification

1. Review the dry run. Add `--go` without `--preview` to submit one batch to
   Xassemblianist/cppwrf-data, wrfref.yml on refs-github. It uses the workflow's default CPPWRF
   source, data-v1 base assets, portable outputs and no restart jobs. Save the printed resume command.
   The tag is unique per dispatch. There is no polling. Use the successful workflow's tag.
2. Run the same command with `--finish rf-…` to preview just the finish phase. Add `--go` to install
   and publish. This needs authenticated gh with release write access, netCDF4, numpy, GNU split,
   a trusted cppwrf-data checkout at `~/cppwrf_scratch/cppwrf-data` (or `--data-repo PATH`),
   the shared scratch locks directory and space for archives, unpacked files and parts.
   Use a clean worktree and keep the spec unchanged.
3. The finish phase uses ci/stage_port_refs.py to check part order and MD5s, unpack portable assets,
   and pack tools/colab/stage_data.py --whole output into 512 MiB parts. It checks case_data.derive,
   records DATA and vm_data.txt, saves the reference lines, adds GPU pending rows to data/claims.tsv,
   and regenerates verified_combos, verified_options and claims. It downloads live data-v3 metadata
   under data-v1.lock then data-v3.lock, refuses duplicate tars, uploads new parts without clobber,
   rechecks the baseline and publishes INDEX.tsv.gz, TARS.txt and SHA256SUMS last. It downloads and
   compares all three again. Part counts and temporary paths are resolved at finish time.
   A local error rolls back generated edits. GitHub release updates are not atomic. After an interrupted
   upload inspect the parts and all three live files before retrying. Never reuse stale metadata.
4. Review and commit the candidate on your task branch, then use the printed `tools/ci/ci_submit.sh`
   command for the CPU cases. Verify the listed GPU cases separately on approved hardware.
   Keep candidate tables off main until the proofs pass. Remove the GPU pending row after GPU proof
   and rerun `python3 tools/claims.py`. No CI job, commit or push is automatic.

For the offline unit test use `~/cppwrf_scratch/bin/gate python3 -B tests/tools/test_reffactory.py -v`.
