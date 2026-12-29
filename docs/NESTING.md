# Nesting in CPPWRF: design

Scope: WRF 4.8.0 two-way (feedback = 1) and one-way (feedback = 0) static nests, odd and even
parent_grid_ratio, the same vertical levels in all domains (no vertical refinement), nests that read
their own wrfinput_d0N (input_from_file = .true.) or, with two or three domains, start from their parent (section "A nest
without an input file"), real-data cases; prescribed moves and vortex following of a nest
of domain 1 (sections "Moving nests" and "Vortex-following nests" below). Not implemented: ideal-case nests,
vertical refinement.

## WRF call sequence (frame/module_integrate.F integrate, recursive per domain)
```
loop over parent steps:
  solve_interface(parent)                     one parent step (solve_em)
  for each child:
    med_nest_force(parent, child)             couple -> interp_domain_em_part1 (copy the coarse
                                              region onto the intermediate grid) ->
                                              force_domain_em_part2 -> nest_forcedown_interp.inc:
                                              bdy_interp for every field with a nest LBC
                                              -> uncouple
    integrate(child)                          parent_time_step_ratio child steps (recursive:
                                              the child forces/feeds back its own children)
    med_nest_feedback(parent, child)          if feedback: copy_fcn (+ smooth_option) of the
                                              child interior onto the parent
```
Nest LBC (share/interp_fcn.F bdy_interp1, SINT): for the boundary zone sz = min(max(spec_zone,
relax_zone+1), spec_bdy_width) = 5 of the child,
  value    = the child's current field (coupled),
  tendency = (sint(parent field at the new parent time) - child field) / dt_parent,
in the same _bxs/_bxe/_bys/_bye slabs as wrfbdy. dtbc restarts at 0 for each parent step and
advances by dt_child (so the child boundary moves linearly to the interpolated parent state).

## Differences of a nested domain from a specified (real-data) domain in solve_em
| piece | specified | nested |
|---|---|---|
| relax coefficients fcx, gcx | 0.1/dt, 1/dt/50 ramp x spongeweight(spec_exp) | same ramp, no spongeweight (module_bc_em.F 1312-1330) |
| W | zero_grad_bdy after advance_w | relax_bdy_dry also for w (mass_weight w, mut), spec_bdytend rw_tend, spec_bdyupdate w (solve_em 1603), spec_bdy_final w (solve_em 4566) |
| moist species | qv only (have_bcs_moist .false.), others flow_dep_bdy | all species relax_bdy_scalar + spec_bdy_scalar (solve_em 2257, 4622) |
| scalars | have_bcs_scalar | all (solve_em 2804) |
| adaptive dt | its step from the parent's: CEILING(parent dt / dt) steps per parent step, adapted only when dtbc ~ 0 | same (adaptation_domain 1, two domains; a step shortened to reach a lateral boundary time is refused while a nest runs: no case reaches one) |
| microphysics spec-zone skip | yes | same |

## Initialisation (share/mediation_integrate.F med_nest_initial, input_from_file)
med_interp_domain(parent, nest) (all 'd' fields by interp_fcn; ht_int, mub_fine, phb_fine kept),
read wrfinput_d0N, blend_terrain(ht, mub, phb) when save_topo_from_real = 1, adjust_tempqv,
med_nest_feedback(parent, nest) right away (the parent changes at t = 0 under feedback),
start_domain(nest), start_domain(parent) again. Details: [NEST_NUMERICS.md](NEST_NUMERICS.md).

## A nest without an input file (input_from_file = .false. or omitted)
WRF fills the nest from its started parent (init_domain_constants, med_interp_domain; share/mediation_integrate.F:662-685,
771-786) and start_em keeps the interpolated MUB and PHB (dyn_em/start_em.F:569-570, 697-713). `nestmove::write_parent_input`
does the same (its file `<output.dir>/d0N/parent_input_d0N.nc` stays there after the run). Two points of WRF decide bits there:
- a nest's ime / jme are ide + 5 rounded up to a multiple of parent_grid_ratio (external/RSL_LITE/module_dm.F:356-361); the
  staggered masks of interp_fcn_sint are read up to there;
- interp_mask_water_field searches the parent's points only.

`input_from_file = .false.` for domain 1 (also the Registry default of a missing entry) keeps the base state of wrfinput_d01.

A nest of a nest opens in its parent's first step (frame/module_integrate.F:318-351), so it is interpolated from its parent
after the parent's second start and first boundary forcing. A resumed run reads the restart files alone, as WRF: no
wrfinput file is needed, for any domain, and one that is there is not read. The restart file is only read, whatever its name
and place. A resumed nest has a file of its own in WRF's sense only with `input_from_file = .true.`: without it CEN_LAT and
CEN_LON come from its XLAT and XLONG.

Projection and land-use attributes of a nest without a file are domain 1's as they stand when the nest opens
(dyn_em/nest_init_utils.F:51-99): a nest of a nest, opened after domain 1's first boundary input, has the land-use attributes of
wrfbdy_d01. Its DX and DY are domain 1's divided by the product of the ratios, in the build's REAL.

One order differs from WRF's: WRF feeds the interpolated nest back before it starts it, CPPWRF after. The nest's start changes
W, SH2O and XICEM of the fields fed back; the parent's own start, which follows, sets them again from fields the nest's start
leaves alone. The runs compared below hold W, PB, ALB, SH2O and XICEM of both domains from the first frame on, one of
them with frozen soil, without a difference. HT_COARSE of the first frame has not been compared.

Compared with WRF 4.8.0 at tolerance 0 on the CPU (tests/verify/cases/94_parent_input.py, 95_parent_input2.py,
96_parent_input3.py), not on a GPU: WSM6, sf_sfclay_physics 1, Noah, YSU (the nest also without a PBL), Kain-Fritsch (the
nest also without), RRTMG; two domains, and a chain of three with either nest or both without a file, two-way at ratios 3 and 3. The rows are single
settings, not every combination of them; the restart files of these runs have been compared for ratio 3 and WSM6 only.

| | FP64 | FP32 |
|---|---|---|
| ratios | 2 to 13, 15 | 2 to 12 |
| one-way, two-way; frozen soil; 2 parent cells from an edge; a USGS input; a nest without a PBL | yes | yes |
| domain 1 with `.false.`: alone, with one nest, with two | yes | yes |
| domain 1 with `.false.` and Morrison or the adaptive time step | yes | not compared |

In the unverified tier (`allow_unverified`), no case runs them on such a nest: mp_physics 0 to 4, radiation other than RRTMG,
hypsometric_opt = 1 (also when wrfinput_d01 has no HYPSOMETRIC_OPT attribute, which makes it 1 for every domain, as in WRF),
smooth_option other than 2 in a two-way run, p_lev_diags / z_lev_diags, a tslist file, no cumulus scheme on domain 1, three
domains one-way or at other ratios than 3 and 3, a restart at another ratio than 3, any GPU build; also domain 1 with
`.false.` in tiles or ranks, or with three domains and another microphysics than WSM6. Refused,
because no WRF run has been compared: two nests of one parent without files, more than three domains, ratios outside the table, other physics, a decomposed run, the adaptive time step,
a moving nest (also with domain 1 `.false.`), sea ice under or next to the nest in the FP32 build, a nest
across 180 degrees longitude or beyond 85 degrees latitude; also a nest with fewer than 2 parent cells to its parent's
west or south edge or fewer than 3 to the east or north one. The WRF runs that would lift these limits are listed in
tests/verify/refs/parent_input5_refs.txt and parent_input6_refs.txt.

WRF tests THM at the first point of the top level for old input on every patch of a distributed run
(dyn_em/start_em.F:597). CPPWRF reproduces the serial run, which tests domain corner (1, 1) only, in any decomposition.

## Land-use attributes of wrfbdy_d01
input_wrf reads MMINLU, ISWATER, ISLAKE, ISICE, ISURBAN and ISOILWATER at each boundary input as well
(share/input_wrf.F:595-900). When wrfbdy_d01 and wrfinput_d01 disagree, domain 1's surface physics takes ISWATER and
ISURBAN of wrfbdy_d01 from its first step on, and the files opened later carry its attributes. An attribute missing in
wrfbdy_d01 leaves the value as it was; any stored value counts, -9999 too. TRUELAT1, TRUELAT2, STAND_LON, MOAD_CEN_LAT and the
other projection attributes are read there as well: a run whose two files disagree is refused, a missing attribute of
wrfinput_d01 counting as 0. A wrfinput file without MMINLU is refused: WRF then runs without LANDUSE.TBL. Compared from a
start for Noah and, on one domain in FP64, for Noah-MP; otherwise refused with a land surface model above 2, urban physics, the
lake model, grav_settling or dfi_opt, and on a restart whose restart file and wrfbdy_d01 disagree. Noah's tables are one set
for all domains in WRF, those of the domain started last: the parent on a cold start, the nest on a restart.

## CPPWRF design
- A domain is a cases::Model (grid, base, state, tendencies, RK3, LateralBC,
  diffusion, physics). A `NestLink` holds parent*, child*, i/j_parent_start, ratio, time ratio,
  feedback, the intermediate coarse arrays and the interpolation kernels (src/nest).
- The time loop is `advance(domain)`: rk->step(domain); for each child: force(link);
  repeat ratio times advance(child); if feedback: feedback(link).
- LateralBC has (a) W as a boundary variable with the nested relax/spec/update/final path,
  (b) any number of scalar species with boundary data (all moist species in nests), (c) the
  nested fcx/gcx, (d) `set_interval_from_device` so force() writes slabs on the device
  without host round trips, and dtbc reset per parent step.
- Verification: WRF runs N1 (one-way) and N2 (two-way), real*8. CPPWRF on the CPU in FP64 is
  bit-identical to WRF on both domains (N2 for 1 h); see [NEST_NUMERICS.md](NEST_NUMERICS.md) section 8.

## PBL parent, LES nests (bl_pbl_physics per domain)
check_a_mundo allows a nest's bl_pbl_physics to be domain 1's or 0, as in WRF's test/em_real/namelist.input.pbl-les
(`bl_pbl_physics = 1, 0, 0`, `diff_opt = 2, 2, 2`, `km_opt = 4, 3, 3`). A domain with 0 runs no PBL scheme: the
PBL tendencies stay zero and diff_opt 2's vertical_diffusion_2 mixes vertically with the domain's km_opt (3-D
Smagorinsky 3 or 1.5-order TKE 2), the surface layer's fluxes at the bottom. No PBL field has nest flags in the
Registry (RUBLTEN ... RQIBLTEN, PBLH, EXCH_H, TKE_PBL, EL_PBL): nothing PBL-specific is interpolated or fed back,
and the packaged fields (TKE_PBL / EL_PBL of MYJ, QNSE, BouLac) exist on the PBL domains only. Translator and model
refuse: a nest value other than domain 1's or 0; 0 under MYNN / EEPS (wrf.exe stops: packaged scalars); 0 with
MYJSFC (sf_sfclay_physics 2, which reads TKE_PBL that WRF does not allocate without the MYJ / BouLac PBL); a moving
nest with another value than domain 1's. Suite cases PLK2N3, PLN3 (two domains), PLT3, PLT3S, PLT3B (three domains) and
their restarted variants (tests/verify/cases/64_pblles.py).

## Moving nests (prescribed moves)

WRF 4.8.0 dmpar (one MPI rank) built with "preset moves" (configure nesting 2: `-DMOVE_NESTS`) runs
`med_nest_move` (share/mediation_nest_move.F) after each nest's `med_nest_feedback` in the parent's step, unless domain
1 is at its stop time (frame/module_integrate.F:446). CPPWRF (src/cases/nest_move.cpp, src/nest/nest_move.hpp, called
from run_nested in the same place) ports, in WRF's order:

1. `time_for_move` / `time_for_move2`: the first move of `move_id` = the nest whose `move_interval` (minutes from the
   clock's start, the restart time in a resumed run) has come, used once (its interval becomes 999999999); the
   innermost-nest corral check against domain 1 (`corral_dist`): a move that would bring the nest within corral_dist
   parent cells of an edge is cancelled in that direction. `|move_cd| > 1`: WRF's "invalid move" error.
2. `shift_domain_em`: every state array of the nest whose MemoryOrder starts with X..Y moves by
   `px = isign(parent_grid_ratio, move_cd_x)` points (x, then y; `p(ips:ipf) = p(ips+px:ipf+px)` over the memory rows,
   `ipf = ide` for x-staggered arrays, else `ide-1`), the halo / extra column included; the imask arrays (1 outside
   the patch, 0 on it) move with them, so 1 marks the strip the move brought in. In CPPWRF these are every field
   allocated while the nest's FieldRegistry scope is active (the model's state, tendencies and physics arrays) and the
   history fields the model does not hold (WrfHistory's move arrays), shifted on host copies.
3. `grid%i_parent_start` / `j_parent_start` += the move, and `nl_set_i/j_parent_start`: the interpolation, the forcing
   and the feedback read the namelist record's values, and the wrfout files' `I_PARENT_START` / `J_PARENT_START` follow
   the move. A serial build (`-DSTUBMPI`) skips `nl_set_*` and step 5's `start_domain` (both under
   `DM_PARALLEL && !STUBMPI`) while its intermediate grid moves: it interpolates from the wrong parent window and is
   not the reference.
4. `med_interp_domain`: every Registry "d" field of the configuration in inc/nest_interpdown_interp.inc's order
   (data/wrf_schema/nest_interpdown-4.8.0.tsv, tools/wrf_schema/gen_nest_interpdown.py), each writing where the
   imask is 1 (interp_fcnm and interp_mask_water_field: everywhere): interp_fcn (SINT), interp_fcni / fcnm /
   fcnm_imask / fcnm_lu (nearest), interp_mask_field, interp_mask_soil, interp_mask_water_field, interp_fcn_blint_ll
   (longitudes). Other functions stop the run with an error.
5. `start_domain(nest)` with `nest%moved` (start_em, not a restart, the first trip): the base state from HGT over
   the whole domain, `t_1 = t_2` and `mu_1 = mu_2` where imask = 1, `ph_1 = ph_2`, then `al`, `p` (from the `_1`
   levels), `alt`, `p_hyd`, `p_hyd_w`, the terrain slopes (TOPOSLPX, TOPOSLPY, LAP_HGT, SLOPE, SLP_AZI), and
   `phy_init` on the new points (set_tiles with imask_nostag; moved: IVGTYP, landuse_init, the effective radii,
   Eta's U10E / V10E = U10 / V10, bl_init's accumulations, myjsfcinit (LOWLYR, UST), Noah's LSMINIT, myjpblinit
   (TKE_PBL, the PBL tendencies, EXCH_H), kf_eta_init, tiedtkeinit / ntiedtkeinit (the cumulus tendencies; New
   Tiedtke's RTHFTEN / RQVFTEN); Thompson's mp_init does nothing on a move; THC), ported with the column physics
   suite for mp_physics 0 / 6 / 8, cu_physics 0 / 1 / 6 / 16, bl_pbl_physics 0 / 1 / 2, sf_sfclay_physics 0 / 1 / 2,
   sf_surface_physics 0 / 2, ra 0 / 4, without urban, the lake model, fractional_seaice, sst_update, tmn_update,
   usemonalb, gwd_opt on the moving nest (domain 1's GWDO is fine), the terrain options and grid_fdda (fg_init's
   fddagdinit); other physics, or none, is an error before the first step (translator and model); Thompson,
   Tiedtke, New Tiedtke and MYJ / Eta on a moving nest are FP64 only (no real*4 reference: the FP32 build refuses
   them);
   `ctopo = ctopo2 = 1` (topo_wind = 0) over the whole nest; `set_physical_bc2d / 3d` (the nest's edge points copied
   into the halo) of u, v, w, ph, t (both levels), mu_1, mu_2, the base state, php, al, alt, tke, moist, scalar and
   the map factors, sina, cosa, e, f. Then
   `u_1 = u_2`, `v_1`, `t_1`, `w_1`, `ph_1`, `tke_1`, `mu_1` where imask = 1. WRF's T (th_phy_m_t0 of the last solve)
   moves with the nest and takes the parent's in the new points.

NEST_POS: the moving build sets it at each domain's input (ht + 500 where ht > 0) and rewrites the parent's after each
feedback (the nest's points `ht * 1.5 + 1000`, elsewhere `ht + 500` where ht is not 0), so wrfout_d01's NEST_POS
differs from the basic build's; CPPWRF writes the moving build's values when moves are configured. The host caches
of latitude / longitude (Model::xlat / xlong, the radiation driver's) follow the move. Not supported (errors): a
moving nest that is not a nest of domain 1, has nests or siblings; tiles or MPI ranks; the adaptive time step;
`parent_grid_ratio` > 3; observation nudging on the moving nest (WRF's should_not_move disables its movement);
passive tracers (`tracers.names`); a nest whose interpolation window leaves domain 1's points (i/j_parent_start < 5 or within
5 parent cells plus the nest of the east / north edge); a resumed run (`run.restart_file`); `time_to_move` with
prescribed moves (verified with vortex following only); branches of the moved nest's phy_init no case reaches: a
cu_physics differing from domain 1's, Tiedtke / New Tiedtke with cudt > 0, Noah on NLCD40 land use or with
rdmaxalb = .false. Restart files within the run need `cppwrf.allow_unverified = true`: domain 1's
alarm writes them after `med_nest_move` as WRF does, and the history fields of the moved nest are WRF's, but its
restart-only fields are not yet (start_domain's RHO and the new strip's WW, RUBLTEN / RVBLTEN; DEFOR11 / DEFOR22 / DIV
at the top level; the preset-moves build's XI / XJ / VC_I / VC_J = -1 and
COMPUTE_VORTEX_CENTER_ALARM as alarm 55).

Verification: the suite cases MV1 (N3 with four moves of d02 at 1, 2, 20 and 40 min; 3 parent steps with history
every step and 1 h) and MV2 (two moves cancelled by the corral) against WRF 4.8.0 dmpar with one MPI rank built with
preset moves (tests/verify/refs/movenest_refs.txt, tests/verify/cases/62_nest_move.py): both domains identical at
tolerance 0 on the CPU and in CUDA FP64, and MV1 in CPU FP32 against WRF real*4's run. MNC (MV1's moves with WRF's CONUS suite:
Thompson, Tiedtke, MYJ / Eta, Noah, RRTMG, gwd_opt 1 on d01) and MNT (the tropical suite: WSM6, New Tiedtke, YSU,
sfclayrev, Noah, RRTMG) against the same WRF build with -r8 -fdefault-double-8 (r8d8dmmove;
tests/verify/refs/movephys_refs.txt, tests/verify/cases/64_nest_move_phys.py): both domains at tolerance 0 on the CPU
and in CUDA FP64.

## Vortex-following nests

WRF 4.8.0 built with vortex following (configure nesting 3: `-DMOVE_NESTS -DVORTEX_CENTER`) compiles the vortex branch
of `time_for_move2` (share/mediation_nest_move.F:349-700) instead of the prescribed moves (num_moves and the move lists
are then not read); everything after the decision (shift, interpolation, start_domain, NEST_POS) is the prescribed
moves' code above. CPPWRF: `[domains] vortex_following = true` (tools/wrf2cppwrf.py `--vortex-following`), the
numerics in src/nest/vortex_center.hpp, the alarm and the state in src/cases/nest_move.cpp (`time_for_move`). The
reference is WRF dmpar with one MPI rank (flavors r8dmvortex / r4dmvortex of the cppwrf-data wrfref workflow;
tests/verify/refs/vortexnest_refs.txt).

1. `time_for_move` (every parent step, after the nest's feedback, as for prescribed moves): nothing while the nest's
   `xtime` (minutesSinceSimulationStart after its last step, REAL) is below `time_to_move` (per domain, REAL minutes);
   the vortex alarm is not consumed then.
2. `COMPUTE_VORTEX_CENTER_ALARM` (set_timekeeping.F:565-583 for the nest when it opens): RingInterval =
   `vortex_interval` minutes (per domain), ringing from the start; `ESMF_ClockAdvance` rings it at a nest step when
   PrevRingTime + interval <= the step's time and adds one interval to PrevRingTime (PrevRingTime starts at the nest's
   start; interval 0 rings every step). CPPWRF replays the nest's steps since the last call with the exact
   `wrf_time::Interval` arithmetic. Only a ringing alarm recomputes the centre (and turns the ringer off).
3. The centre (alarm ringing), on the nest's whole domain (`wrf_patch_to_global_real`; with one rank WRF's monitor
   loops over the global copy, j outer, i inner):
   - `compute_500mb_height` (share/module_compute_geop.F): per mass column `pressure = p + pb`, `geopotential =
     0.5 * (ph + phb + ph(k+1) + phb(k+1))` (that order), `interp_p` at `track_level` (one value, Pa): a column whose
     lowest level is above the level gets 9.81e5; otherwise the first level kp >= 2 whose pressure, truncated to an
     INTEGER (`pk`), is not above track_level, and the linear weights in pressure; / 9.81. The fields are the nest's
     ph_2, phb, p, pb at the end of its last step (CPPWRF: the model's state and base state, downloaded).
   - the search box: the whole domain (`ids .. ide-1`) the first time (vc_i, vc_j < 0), else `vc -+ 60 *
     vortex_interval * max_vortex_speed / dx` (an INTEGER product over REAL dx = check_a_mundo's dx(1) / ratio),
     clipped to the domain and truncated to INTEGERs;
   - in the box: `psfc + 11.38 * ht` and its minimum (printed on the ATCF line only), the first lowest height
     (strict `<`: ties go to the first point in loop order) and the highest (only checked to exist); fatal errors as
     WRF's when none is found;
   - xi, xj = the first guess the first time; the smoothing window `first guess -+ 100000 / dx`, clipped to
     `[1, ide-2]` / `[1, jde-2]` and truncated; vmax over it; `pbar`, `ipbar`, `jpbar` = the sums of `vmax - height`
     and its products with `i - is`, `j - js` (loop order); if pbar /= 0: `xi = (0 * xi + 1 * (is + ipbar / pbar)) /
     (0 + 1)`, `vc_i = xi + .5` (and in j); else they stay.
4. The move (every call, ringing or not): `dc = (ide - ids + 1) / 2.`, `disp = vc - dc`, limited to +-6, `move_cd =
   INT(disp / parent_grid_ratio)` limited to +-1; `vc -= move_cd * ratio`. The corral check of time_for_move then
   cancels a move toward domain 1's edge and gives vc the cancelled move back (`vc_i += move_cd_x * pgr`).
5. Reductions and decompositions: every reduction above is a host loop in WRF's order over the whole nest; moving
   nests are refused with tiles or MPI ranks (one patch), and the fields are downloaded from the GPU, so CPU, CUDA
   FP64 and FP32 run the same host code. A decomposed port would gather the global height / psfc / ht first (as WRF's
   `wrf_patch_to_global_real`) and run these loops on one rank, broadcasting vc_i / vc_j.
6. Restart: WRF keeps xi, xj, vc_i, vc_j in wrfrst (Registry `r`) and warns when a run restarts off the vortex
   interval; CPPWRF refuses a resumed run with moving nests.
7. Not supported (errors): more than one nest (WRF moves every nest; CPPWRF one nest of domain 1 without nests),
   `track_level` outside (0, 2^24), `vortex_interval` / `max_vortex_speed` outside 0 .. (2^31 - 1) / 60 or an
   overflowing `60 * vortex_interval * max_vortex_speed`, the vortex keys without `vortex_following`, restart files
   written within the run (WRF's wrfrst holds XI, XJ, VC_I, VC_J), and everything refused for prescribed moves (the
   physics a moved nest's phy_init is ported for, column physics required, and no grid_fdda on the nest, checked
   before the first step); Thompson, Tiedtke / New Tiedtke and MYJ / Eta are proven with prescribed moves only (MNC,
   MNT) and refused with vortex following.
   `dx` of the search is check_a_mundo's `dx(1) / REAL(parent_grid_ratio)` from domain 1's grid spacing, in REAL. The differential test tests/nest/vortex (ctest -L diff) checks
   compute_500mb_height of WRF's -r8 build and a copy of the search and move lines against vortex_center.hpp byte for
   byte.

Verification: the suite cases VX1 (vortex alarm every minute, moves at 1 and 2 min; 3 parent steps with history
every step and 1 h) and VX2 (10 min, eight moves, the corral cancelling the moves toward domain 1's south edge) against
WRF 4.8.0 dmpar with one MPI rank built with vortex following (r8dmvortex; tests/verify/refs/vortexnest_refs.txt,
tests/verify/cases/63_nest_vortex.py): both domains identical at tolerance 0 on the CPU and in CUDA FP64, and VX1 in
CPU FP32 against WRF real*4's run (r4dmvortex).
