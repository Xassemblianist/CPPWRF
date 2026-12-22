# CPPWRF CPU FP32 identity with WRF real\*4

The CPU FP32 and default CUDA FP32 identity builds match WRF v4.8.0 default real\*4 (gfortran 14.2, glibc 2.41, one process)
at tolerance 0 for the verified cases listed here. See [STATUS.md](STATUS.md) for the current CPU and CUDA results
and the summary below the case table for the FP32 suite totals.

**Release history for 1.8.2.** The cases added in that release (N3E5 and the FP32 parity
cases, `cpu_sp`) match WRF real\*4 in the CPU FP32 build (CPU CI at `8196fa7f`, and again at `1e91a5e5`, the last commit
that changes code, tools or data, pipeline 3184323397; later commits change docs only), and the whole 1.8.2 `cuda_sp_id`
suite, with their 88 CUDA FP32 identity twins, passed at tolerance 0 on a Colab L4 (sm_89, nvcc 13.1.115) at
`8196fa7f` (354/354).
Spectral nudging has both serial and one-rank dmpar
references. See [STATUS.md](STATUS.md) for FP64 and [FP32_ACCURACY.md](FP32_ACCURACY.md) for fast CUDA FP32.
Which option values the FP32 builds accept, and which stop a run, is stated once, in the User Guide's
[Option values of the FP32 builds](USER_GUIDE.md#option-values-of-the-fp32-builds).

## What is identical

| Case | Physics | Reference | Compared | Result |
|---|---|---|---|---|
| `real_p1_fp32_cpu` | P1: revised MM5 surface layer, Noah, YSU, no microphysics / cumulus / radiation | WRF real\*4 run_P1/steps (3 minutes, history every step) | 4 frames x 175 variables | identical |
| `real_p1_fp32_cpu_1h` | P1 | WRF real\*4 run_P1 (1 h) | 13 variables at 1 h | identical |
| `real_p9_fp32_cpu_1h` | P9: Eta surface layer, Noah, MYJ | WRF real\*4 run_P9 (1 h) | 13 variables at 1 h | identical |
| `real_p2_fp32_cpu_1h` | P2: P1 + Kain-Fritsch | WRF real\*4 run_P2 (1 h) | 13 variables at 1 h | identical |
| `real_p3_fp32_cpu_1h` | P3: P1 + RRTMG LW/SW (radt 1 min) | WRF real\*4 run_P3 (1 h) | 13 variables at 1 h | identical |
| `real_p4_fp32_cpu` | P4: P1 + Kain-Fritsch + WSM6 + RRTMG LW/SW (radt 1 min, clouds, WSM6 effective radii), diff_opt 1 / km_opt 4 | WRF real\*4 run_P4_cpu_sp/steps (3 minutes, history every step) | 4 frames x 197 variables | identical |
| `real_p4_fp32_cpu_1h` | P4 | WRF real\*4 run_P4_cpu_sp (1 h, history every 10 minutes) | 7 frames x 219 variables | identical |
| `real_nmp1_fp32_cpu_1h` | NMP1: Noah-MP | WRF real\*4 run_NMP1 (1 h) | 13 variables at 1 h | identical |
| `real_p6_fp32_cpu` | P6: P1 + Thompson (mp_physics 8) | WRF real\*4 run_P6_cpu_sp/steps (3 minutes, history every step) | 4 frames x 167 variables | identical |
| `real_p6_fp32_cpu_1h` | P6 | WRF real\*4 run_P6_cpu_sp (1 h, history at 0 and 1 h) | 2 frames x 167 variables | identical |
| `real_mynn_fp32_cpu` | MYNN: P6 with the MYNN surface layer and the MYNN-EDMF PBL (icloud_bl 1) + RRTMG LW/SW (radt 10 min) | WRF real\*4 run_MYNN_cpu_sp/steps (3 minutes, history every step) | 4 frames x 217 variables | identical |
| `real_mynn_fp32_cpu_1h` | MYNN | WRF real\*4 run_MYNN_cpu_sp (1 h, history every 10 minutes) | 7 frames x 217 variables | identical |
| `real_c01_fp32_cpu` | C01: P6 with the aerosol-aware Thompson (mp_physics 28, aer_init_opt 0: thompson_init's QNWFA / QNIFA profiles and QNWFA2D) | WRF real\*4 run_C01_cpu_sp/steps (3 minutes, history every step) | 4 frames x 174 variables | identical |
| `real_c01_fp32_cpu_1h` | C01 | WRF real\*4 run_C01_cpu_sp (1 h, history every 10 minutes) | 7 frames x 174 variables | identical |
| `real_p4d6_fp32_cpu` | D6: P4 with WDM6 (mp_physics 16; CCN from ccn_conc) | WRF real\*4 run_D6_cpu_sp/steps (3 minutes, history every step) | 4 frames x 200 variables | identical |
| `real_p4d6_fp32_cpu_1h` | D6 | WRF real\*4 run_D6_cpu_sp (1 h, history every 10 minutes) | 7 frames x 222 variables | identical |
| `real_p4d5_fp32_cpu` | D5: P4 with WDM5 (mp_physics 14) | WRF real\*4 run_D5_cpu_sp/steps | 4 frames x 199 variables | identical |
| `real_p4d5_fp32_cpu_1h` | D5 | WRF real\*4 run_D5_cpu_sp (1 h) | 7 frames x 221 variables | identical |
| `real_morr_fp32_cpu` | MORR: P4 with Morrison (mp_physics 10, hail) | WRF real\*4 run_MORR_cpu_sp/steps | 4 frames x 201 variables | identical |
| `real_morr_fp32_cpu_1h` | MORR | WRF real\*4 run_MORR_cpu_sp (1 h) | 7 frames x 223 variables | identical |
| `real_morg_fp32_cpu` | MORG: P4 with Morrison (graupel, morr_rimed_ice 0), no cumulus | WRF real\*4 run_MORG_cpu_sp/steps | 4 frames x 201 variables | identical |
| `real_morg_fp32_cpu_1h` | MORG | WRF real\*4 run_MORG_cpu_sp (1 h) | 7 frames x 219 variables | identical |
| `real_g2_fp32_cpu` | G2: P2 with the gravity wave drag (gwd_opt 1) | WRF real\*4 run_G2_cpu_sp/steps | 4 frames x 174 variables | identical |
| `real_g2_fp32_cpu_1h` | G2 | WRF real\*4 run_G2_cpu_sp (1 h) | 7 frames x 196 variables | identical |
| `real_n1_fp32_cpu` | N1: one-way nest (d02 5 km, ratio 3), no physics | WRF real\*4 run_N1_cpu_sp/steps (3 minutes, history every d01 and d02 step) | 14 frames x 318 variables (both domains) | identical |
| `real_n1_fp32_cpu_1h` | N1 | WRF real\*4 run_N1_cpu_sp (1 h, history every 10 minutes) | 14 frames x 318 variables | identical |
| `real_n3_fp32_cpu` | N3: two-way nest (feedback, smooth_option 2) with the P4 physics on both domains | WRF real\*4 run_N3_cpu_sp/steps (3 minutes, history every minute) | 8 frames x 394 variables | identical |
| `real_n3_fp32_cpu_1h` | N3 | WRF real\*4 run_N3_cpu_sp (1 h) | 14 frames x 394 variables | identical |
| `real_mon3_fp32_cpu` | MON3: N3 with monotonic moist and scalar advection (moist_adv_opt / scalar_adv_opt 2) | WRF real\*4 run_MON3_cpu_sp/steps | 8 frames x 394 variables | identical |
| `real_mon3_fp32_cpu_1h` | MON3 | WRF real\*4 run_MON3_cpu_sp (1 h) | 14 frames x 394 variables | identical |
| `real_linn3_fp32_cpu` | LINN3: N3 with Lin (mp_physics 2) on both domains | WRF real\*4 run_LINN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 394 variables | identical |
| `real_linn3_fp32_cpu_1h` | LINN3 | WRF real\*4 run_LINN3_r4 (1 h) | 14 frames x 394 variables | identical |
| `real_linn3r_fp32_cpu_1h` | LINN3R: LINN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_LINN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 394 variables, and the wrfrst files at 30 min | identical |
| `real_d6n3_fp32_cpu` | D6N3: N3 with WDM6 (mp_physics 16) on both domains | WRF real\*4 run_D6N3_r4/steps (3 parent steps, history every parent step) | 8 frames x 400 variables | identical |
| `real_d6n3_fp32_cpu_1h` | D6N3 | WRF real\*4 run_D6N3_r4 (1 h) | 14 frames x 400 variables | identical |
| `real_d6n3r_fp32_cpu_1h` | D6N3R: D6N3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_D6N3_r4 (1 h, wrfrst at 30 min) | 14 frames x 400 variables, and the wrfrst files at 30 min | identical |
| `real_d5n3_fp32_cpu` | D5N3: N3 with WDM5 (mp_physics 14) on both domains | WRF real\*4 run_D5N3_r4/steps (3 parent steps, history every parent step) | 8 frames x 398 variables | identical |
| `real_d5n3_fp32_cpu_1h` | D5N3 | WRF real\*4 run_D5N3_r4 (1 h) | 14 frames x 398 variables | identical |
| `real_tan3_fp32_cpu` | TAN3: N3 with the aerosol-aware Thompson (mp_physics 28) on both domains | WRF real\*4 run_TAN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 412 variables | identical |
| `real_tan3_fp32_cpu_1h` | TAN3 | WRF real\*4 run_TAN3_r4 (1 h) | 14 frames x 412 variables | identical |
| `real_tan3r_fp32_cpu_1h` | TAN3R: TAN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_TAN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 412 variables, and the wrfrst files at 30 min | identical |
| `real_tan3w_fp32_cpu` | TAN3W: TAN3 on real.exe real\*4's mp_physics 28 inputs (wif_input_opt 1) | WRF real\*4 run_TAN3W_r4/steps (3 parent steps) | 8 frames | identical |
| `real_tan3w_fp32_cpu_1h` | TAN3W | WRF real\*4 run_TAN3W_r4 (1 h) | 14 frames | identical |
| `real_tan3wr_fp32_cpu_1h` | TAN3WR: TAN3W restarted at 30 min from its own wrfrst files | WRF real\*4 run_TAN3WR_r4 (1 h, resumed from its wrfrst files at 30 min) | 14 frames, and the wrfrst files at 30 min | identical |
| `real_nmpn3_fp32_cpu` | NMPN3: N3 with Noah-MP (sf_surface_physics 4) on both domains | WRF real\*4 run_NMPN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 556 variables | identical |
| `real_nmpn3_fp32_cpu_1h` | NMPN3 | WRF real\*4 run_NMPN3_r4 (1 h) | 14 frames x 556 variables | identical |
| `real_nmpn3r_fp32_cpu_1h` | NMPN3R: NMPN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_NMPN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 556 variables, and the wrfrst files at 30 min | identical |
| `real_ruc4_fp32_cpu` | RUC4: P4 with the RUC LSM (sf_surface_physics 3, 9 levels) | WRF real\*4 run_RUC4_r4/steps | 4 frames x 222 variables | identical |
| `real_ruc4_fp32_cpu_1h` | RUC4 | WRF real\*4 run_RUC4_r4 (1 h) | 7 frames x 222 variables | identical |
| `real_ruc4_fp32_cpu_1h_rst` | RUC4 restarted at 30 min from its own wrfrst file | WRF real\*4 run_RUC4_r4 (1 h, wrfrst at 30 min) | 7 frames x 222 variables, and 649 of the 650 wrfrst variables (TSNAV waived: WRF's uninitialised ILNB) | identical |
| `real_p4n18_fp32_cpu` | N18: P4 with NSSL 2-moment (mp_physics 18) | WRF real\*4 run_N18_r4/steps | 4 frames x 231 variables | identical |
| `real_p4n18_fp32_cpu_1h` | N18 | WRF real\*4 run_N18_r4 (1 h) | 7 frames x 231 variables | identical |
| `real_p4n18_fp32_cpu_1h_rst` | N18 restarted at 30 min from its own wrfrst file | WRF real\*4 run_N18_r4 (1 h, wrfrst at 30 min) | 7 frames x 231 variables, and the wrfrst file (656 variables) | identical |
| `real_p3mp_fp32_cpu` | P3MP: P4 with P3 (mp_physics 50) | WRF real\*4 run_P3MP_r4/steps | 4 frames x 225 variables | identical |
| `real_p3mp_fp32_cpu_1h` | P3MP | WRF real\*4 run_P3MP_r4 (1 h) | 7 frames x 225 variables | identical |
| `real_p3mp_fp32_cpu_1h_rst` | P3MP restarted at 30 min from its own wrfrst file | WRF real\*4 run_P3MP_r4 (1 h, wrfrst at 30 min) | 7 frames x 225 variables, and the wrfrst file (648 variables) | identical |
| `real_rucn3_fp32_cpu` | RUCN3: N3 with the RUC LSM on both domains | WRF real\*4 run_RUCN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 400 variables | identical |
| `real_rucn3_fp32_cpu_1h` | RUCN3 | WRF real\*4 run_RUCN3_r4 (1 h) | 14 frames x 400 variables | identical |
| `real_rucn3r_fp32_cpu_1h` | RUCN3R: RUCN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_RUCN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 400 variables, and the wrfrst files at 30 min | identical |
| `real_nsn3_fp32_cpu` | NSN3: N3 with NSSL 2-moment (mp_physics 18) on both domains | WRF real\*4 run_NSN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 418 variables | identical |
| `real_nsn3_fp32_cpu_1h` | NSN3 | WRF real\*4 run_NSN3_r4 (1 h) | 14 frames x 418 variables | identical |
| `real_nsn3r_fp32_cpu_1h` | NSN3R: NSN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_NSN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 418 variables, and the wrfrst files at 30 min | identical |
| `real_p3n3_fp32_cpu` | P3N3: N3 with P3 (mp_physics 50) on both domains | WRF real\*4 run_P3N3_r4/steps (3 parent steps, history every parent step) | 8 frames x 406 variables | identical |
| `real_p3n3_fp32_cpu_1h` | P3N3 | WRF real\*4 run_P3N3_r4 (1 h) | 14 frames x 406 variables | identical |
| `real_p3n3r_fp32_cpu_1h` | P3N3R: P3N3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_P3N3_r4 (1 h, wrfrst at 30 min) | 14 frames x 406 variables, and the wrfrst files at 30 min | identical |
| `real_lk1_fp32_cpu` | LK1: P4 with the CLM lake model (sf_lake_physics 1, use_lakedepth 0) | WRF real\*4 run_LK1_r4/steps | 4 frames x 241 variables | identical |
| `real_lk1_fp32_cpu_1h` | LK1 | WRF real\*4 run_LK1_r4 (1 h) | 7 frames x 241 variables | identical |
| `real_lk1_fp32_cpu_1h_rst` | LK1 restarted at 30 min from its own wrfrst file | WRF real\*4 run_LK1_r4 (1 h, wrfrst at 30 min) | 7 frames x 241 variables, and the wrfrst file (667 variables) | identical |
| `real_p4u_fp32_cpu` | U4: P4 with the single-layer UCM (sf_urban_physics 1, URBPARM.TBL) | WRF real\*4 run_U4_r4/steps | 4 frames x 219 variables | identical |
| `real_p4u_fp32_cpu_1h` | U4 | WRF real\*4 run_U4_r4 (1 h) | 7 frames x 219 variables | identical |
| `real_p4u_fp32_cpu_1h_nrst` | U4 restarted at 30 min from its own native restart file | WRF real\*4 run_U4_r4 (1 h) | 7 frames x 219 variables | identical |
| `real_p4ur_fp32_cpu_1h` | U4R: U4 restarted at 30 min from its own wrfrst file | WRF real\*4 run_U4R_r4 (1 h, resumed from its wrfrst at 30 min) | 7 frames x 219 variables, and the wrfrst file at 30 min (but FLXHUMVG_URB / FLXHUMT_URB) | identical |
| `real_lkn3_fp32_cpu` | LKN3: N3 with the lake model on both domains | WRF real\*4 run_LKN3_r4/steps (3 parent steps, history every parent step) | 8 frames x 438 variables | identical |
| `real_lkn3_fp32_cpu_1h` | LKN3 | WRF real\*4 run_LKN3_r4 (1 h) | 14 frames x 438 variables | identical |
| `real_lkn3r_fp32_cpu_1h` | LKN3R: LKN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_LKN3_r4 (1 h, wrfrst at 30 min) | 14 frames x 438 variables, and the wrfrst files at 30 min | identical |
| `real_fer1_fp32_cpu` | FER1: P4 with Ferrier-Aligo (mp_physics 5) | WRF real\*4 run_FER1_r4/steps | 4 frames | identical |
| `real_fer1_fp32_cpu_1h` | FER1 | WRF real\*4 run_FER1_r4 (1 h) | 7 frames | identical |
| `real_fer1_fp32_cpu_1h_rst` | FER1 restarted at 30 min from its own wrfrst file | WRF real\*4 run_FER1_r4 (1 h, wrfrst at 30 min) | 7 frames, and the wrfrst file | identical |
| `real_fen3_fp32_cpu` | FEN3: N3 with Ferrier-Aligo on both domains | WRF real\*4 run_FEN3_r4/steps (3 parent steps, history every parent step) | 8 frames (both domains) | identical |
| `real_fen3_fp32_cpu_1h` | FEN3 | WRF real\*4 run_FEN3_r4 (1 h) | 14 frames | identical |
| `real_fen3r_fp32_cpu_1h` | FEN3R: FEN3 restarted at 30 min | WRF real\*4 run_FEN3R_r4 (WRF's run resumed from its wrfrst files at 30 min: the nest's restart sets CBFR from the nest's dt) | 14 frames, and the wrfrst files at 30 min | identical |
| `real_adn3_fp32_cpu{,_1h}` | ADN3: N3 with the adaptive time step on both domains (adaptation_domain 1) | WRF real\*4 run_ADN3_r4 (3 minutes, 1 h) | both domains | identical |
| `real_oml1_fp32_cpu{,_1h}` | OML1: P4 with the 1-D ocean mixed layer (sf_ocean_physics 1) | WRF real\*4 run_OML1_r4 (3 minutes, 1 h) | history | identical |
| `real_oml1_fp32_cpu_1h_rst` | OML1 restarted at 30 min from its own wrfrst file | WRF real\*4 run_OML1_r4 (1 h) | history | identical |
| `real_bp4_fp32_cpu{,_1h}` | BP4: P4 with the BEP urban canopy model (sf_urban_physics 2, Noah, YSU) | WRF real\*4 run_BP4_r4 (3 minutes, 1 h) | history | identical |
| `real_bp4r_fp32_cpu_1h` | BP4R: BP4 restarted at 30 min from its own wrfrst file | WRF real\*4 run_BP4R_r4 (1 h, resumed from its wrfrst at 30 min) | history | identical |
| `real_bp4_fp32_cpu_1h_nrst`, `real_bm4_fp32_cpu_1h_nrst` | BP4 / BM4 resumed at 30 min from CPPWRF's own restart file | WRF real\*4 run_BP4_r4 / run_BM4_r4 (1 h) | history | identical |
| `real_bm4_fp32_cpu{,_1h}` | BM4: P4 with BEP+BEM (sf_urban_physics 3, Noah, YSU) | WRF real\*4 run_BM4_r4 (3 minutes, 1 h) | history | identical |
| `real_gs_fp32_cpu{,_1h}` | GS: G2 with the NOAA/GSL orographic drag (gwd_opt 3, gwd_diags 1, YSU) | WRF real\*4 run_GS_r4 (3 steps, 1 h) | history | identical |
| `real_sh_fp32_cpu{,_1h}`, `real_sho_fp32_cpu{,_1h}` | SH / SHO: P4 with the Shin-Hong PBL (bl_pbl_physics 11; SHO with its options) | WRF 4.8.0 real\*4 with the fix of WRF PR #2376, run_SH_r4 / run_SHO_r4 (3 minutes, 1 h) | history | identical |
| `real_icl2_fp32_cpu{,_1h}`, `real_icl3_fp32_cpu{,_1h}` | ICL2 / ICL3: P4 at 06 UTC with icloud 2 / 3 | WRF real\*4 (3 minutes, 1 h) | history | identical |
| `real_swi1_fp32_cpu{,_1h}` | SWI1: P4 at 06 UTC with swint_opt 1, radt 7 | WRF real\*4 (3 minutes, 1 h) | history | identical |
| `real_aer1_fp32_cpu{,_1h}` | AER1: P4 at 06 UTC with aer_opt 1 (Tegen climatology) | WRF real\*4 (3 minutes, 1 h) | history | identical |
| `real_pwp1_fp32_cpu{,_1h,_1h_rst}` | PWP1: P4 with the 3-D PWP ocean (sf_ocean_physics 2); restarted at 30 min from its own wrfrst file | WRF real\*4 run_PWP1_r4 (3 minutes, 1 h) | history | identical |
| `real_sms1_fp32_cpu{,_1h,_1h_rst}` | SMS1: P4 with SMS-3DTKE (km_opt 5, diff_opt 2, no PBL scheme); restarted at 30 min from its own wrfrst file | WRF real\*4 run_SMS1_r4 (3 steps, 1 h) | history | identical |
| `real_lkn3m_fp32_cpu` | LKN3M: LKN3 with lake points of one domain only under the nest | WRF real\*4 run_LKN3M_r4/steps | 8 frames x 438 variables | identical |
| `real_lkn3m_fp32_cpu_1h` | LKN3M | WRF real\*4 run_LKN3M_r4 (1 h) | 14 frames x 438 variables | identical |
| `real_nmpsn_fp32_cpu` | NMPSN: NMPN3 with snow over the nest (zero to two Noah-MP snow layers; ISNOW fed back) | WRF real\*4 run_NMPSN_r4/steps (3 parent steps, history every parent step) | 8 frames x 556 variables | identical |
| `real_nmpsn_fp32_cpu_1h` | NMPSN | WRF real\*4 run_NMPSN_r4 (1 h) | 14 frames x 556 variables | identical |
| `real_nmpsz_fp32_cpu` | NMPSZ: NMPSN with ZSNSO in both wrfinput files (the nest reads it from its input) | WRF real\*4 run_NMPSZ_r4/steps (3 parent steps) | 8 frames x 556 variables | identical |
| `real_lkin_fp32_cpu` | LKIN: LKN3 with lake ice at lake points of both domains (two-way; the second phy_init of the nest and its parent) | WRF real\*4 run_LKIN_r4/steps (3 parent steps) | 8 frames x 438 variables | identical |
| `real_lkin_fp32_cpu_10m` | LKIN | WRF real\*4 run_LKIN_r4 (10 min) | 4 frames x 438 variables | identical |
| `real_lkino_fp32_cpu` | LKINO: LKIN with a one-way nest (feedback 0) | WRF real\*4 run_LKINO_r4/steps (3 parent steps) | 8 frames x 438 variables | identical |
| `real_lkino_fp32_cpu_10m` | LKINO | WRF real\*4 run_LKINO_r4 (10 min) | 4 frames x 438 variables | identical |
| `real_ucn3_fp32_cpu` | UCN3: N3 with the UCM on both domains | WRF real\*4 run_UCN3_r4/steps | 8 frames x 394 variables | identical |
| `real_ucn3_fp32_cpu_1h` | UCN3 | WRF real\*4 run_UCN3_r4 (1 h) | 14 frames x 394 variables | identical |
| `real_ucn3r_fp32_cpu_1h` | UCN3R: UCN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_UCN3R_r4 (1 h, resumed from its wrfrst files at 30 min) | 14 frames x 394 variables, and the wrfrst files at 30 min (but FLXHUMVG_URB / FLXHUMT_URB) | identical |
| `real_n3t20_fp32_cpu` | N3T20: three domains (N3T) with d01 dt 20 s, so d03's REAL grid%dt is real(real(20 / 3) / 3) | WRF real\*4 run_N3T20_r4/steps (3 d01 steps, history every d01 step) | every domain | identical |
| `real_n3t20_fp32_cpu_30m` | N3T20 | WRF real\*4 run_N3T20_r4 (30 min) | every domain | identical |
| `real_n3t20r_fp32_cpu_30m` | N3T20R: N3T20 restarted at 15 min from its own wrfrst files | WRF real\*4 run_N3T20_r4 (30 min, wrfrst at 15 min) | every domain, and the wrfrst files at 15 min | identical |
| `real_n3e5_fp32_cpu` | N3E5: N3T20 with epssm 0.1 / 0.1 / 0.5 (d03's acoustic off-centring away from the default) | WRF real\*4 run_N3E5_r4/steps (3 d01 steps, history every d01 step) | every domain | identical |
| `real_n3e5_fp32_cpu_1h` | N3E5 | WRF real\*4 run_N3E5_r4 (1 h, history every 10 min) | every domain | identical |
| `real_plz_fp32_cpu_1h` | PLZ: P4 with p_lev_diags = 1 and z_lev_diags = 1 every 10 min | WRF real\*4 run_PLZ_r4 (1 h) | history and the auxhist23 / auxhist22 files | identical |
| `real_nwp1_fp32_cpu_1h` | NWP1: P4 (WSM6) with nwp_diagnostics = 1 (do_radar_ref 1: REFL_10CM, REFD_MAX and the NWP maxima) | WRF real\*4 run_NWP1_r4 (1 h, history every 20 min) | history | identical |
| `real_iev_fp32_cpu{,_1h}` | IEV: implicit-explicit vertical advection (zadvect_implicit 1, w_crit_cfl 2) with the physics of WRF's namelist.input.IEVA.4km, dt 180 s | WRF real\*4 run_IEV_r4/steps (3 steps) and run_IEVH_r4 (1 h, history every 15 min) | history | identical |
| `real_ievk_fp32_cpu{,_1h}` | IEVK: IEVA with the P4 physics | WRF real\*4 run_IEVK_r4/steps (3 steps) and run_IEVKH_r4 (1 h) | history | identical |
| `real_plk2n3_fp32_cpu{,_1h}` | PLK2N3: N3 with YSU on d01 and no PBL scheme on d02 (LES nest: diff_opt 2, km_opt 4, 2) | WRF real\*4 run_PLK2N3_r4 (3 parent steps, 1 h) | both domains | identical |
| `real_plk2n3r_fp32_cpu_1h` | PLK2N3R: PLK2N3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_PLK2N3_r4 (1 h, wrfrst at 30 min) | both domains | identical |
| `real_pln3_fp32_cpu` | PLN3: PLK2N3 with km_opt 4, 3 | WRF real\*4 run_PLN3_r4 (3 parent steps) | both domains | identical |
| `real_stk_fp32_cpu{,_1h}`, `real_stkv_fp32_cpu{,_1h}` | STK / STKV: P4 with SKEBS (skebs = 1; STKV: skebs_vertstruc = 1, nens = 3) | WRF real\*4 run_STK_r4 / run_STKV_r4 (3 minutes, 1 h) | history incl. the patterns | identical |
| `real_stp_fp32_cpu{,_1h}`, `real_str_fp32_cpu{,_1h}`, `real_spp_fp32_cpu{,_1h}` | STP / STR / SPP: P4 with SPPT / rand_perturb / the SPP patterns | WRF real\*4 run_STP_r4 / run_STR_r4 / run_SPP_r4 (3 minutes, 1 h) | history incl. the patterns | identical |
| `real_sta_fp32_cpu{,_1h}`, `dropin_sta_fp32_cpu` | STA: P4 with all of the stochastic schemes (also through the drop-in launcher) | WRF real\*4 run_STA_r4 (3 minutes, 1 h) | history incl. the patterns | identical |
| `real_star_fp32_cpu_1h_rst` | STAR: STA restarted at 30 min from its wrfrst file | WRF real\*4 run_STAR_r4 (1 h, resumed from its wrfrst at 30 min) | history | identical |
| `real_kesskf_fp32_cpu` | KESSKF: P4 with Kessler (mp_physics 1) | WRF real\*4 run_KESSKF_cpu_sp/steps | 4 frames x 194 variables | identical |
| `real_kesskf_fp32_cpu_1h` | KESSKF | WRF real\*4 run_KESSKF_cpu_sp (1 h) | 7 frames x 216 variables | identical |
| `real_acm7_fp32_cpu` | ACM7: P4 with the ACM2 PBL over the Pleim-Xiu surface layer | WRF real\*4 run_ACM7_cpu_sp/steps | 4 frames x 197 variables | identical |
| `real_acm7_fp32_cpu_1h` | ACM7 | WRF real\*4 run_ACM7_cpu_sp (1 h) | 7 frames x 219 variables | identical |
| `real_q4_fp32_cpu` | Q4: P4 with the QNSE PBL and surface layer | WRF real\*4 run_Q4_cpu_sp/steps | 4 frames x 201 variables | identical |
| `real_q4_fp32_cpu_1h` | Q4 | WRF real\*4 run_Q4_cpu_sp (1 h) | 7 frames x 223 variables | identical |
| `real_t6_fp32_cpu` | T6: P2 with Tiedtke (cu_physics 6) | WRF real\*4 run_T6_cpu_sp/steps | 4 frames x 160 variables | identical |
| `real_t6_fp32_cpu_1h` | T6 | WRF real\*4 run_T6_cpu_sp (1 h) | 7 frames x 181 variables | identical |
| `real_p7_fp32_cpu` | P7: P2 with New Tiedtke (cu_physics 16) | WRF real\*4 run_P7_cpu_sp/steps | 4 frames x 160 variables | identical |
| `real_p7_fp32_cpu_1h` | P7 | WRF real\*4 run_P7_cpu_sp (1 h) | 7 frames x 181 variables | identical |
| `real_dud4_fp32_cpu` | DUD4: P4 with the Dudhia shortwave (ra_sw_physics 1) | WRF real\*4 run_DUD_cpu_sp/steps | 4 frames x 181 variables | identical |
| `real_dud4_fp32_cpu_1h` | DUD4 | WRF real\*4 run_DUD_cpu_sp (1 h) | 7 frames x 203 variables | identical |
| `real_slab1_fp32_cpu` | SLAB1: P1 with the 5-layer thermal diffusion land surface (sf_surface_physics 1) | WRF real\*4 run_SLAB1_cpu_sp/steps | 4 frames x 159 variables | identical |
| `real_slab1_fp32_cpu_1h` | SLAB1 | WRF real\*4 run_SLAB1_cpu_sp (1 h) | 7 frames x 174 variables | identical |
| `real_l4_fp32_cpu{,_1h}` | L4: Purdue Lin | WRF real\*4, short and 1 h | history | identical |
| `real_mv1_fp32_cpu{,_1h}` | MV1: prescribed nest moves | WRF real\*4 dmpar, short and 1 h | both domains | identical |
| `real_vx1_fp32_cpu{,_1h}` | VX1: vortex-following nest | WRF real\*4 dmpar, short and 1 h | both domains | identical |
| `real_mv2_fp32_cpu` | MV2: prescribed moves cancelled by the corral (corral_dist 39) | WRF real\*4 dmpar, 3 parent steps | both domains | identical |
| `real_vx2_fp32_cpu` | VX2: vortex following with vortex_interval 1, max_vortex_speed 20, track_level 70000, time_to_move 2, corral_dist 28 (vortex_interval and max_vortex_speed do not change the moves: run with cppwrf.allow_unverified, both stay unproven) | WRF real\*4 dmpar, 10 min | both domains | identical |
| `real_fis3_fp32_cpu` | FIS3: N3 with the nest read through input stream 2 (fine_input_stream 2) | WRF real\*4 run_FIS3_r4/steps (3 parent steps, history every parent step) | 8 frames x 394 variables | identical |
| `real_fis3_fp32_cpu_1h` | FIS3 | WRF real\*4 run_FIS3_r4 (1 h) | 14 frames x 394 variables | identical |
| SN4A–C (short and 1 h) | Spectral nudging, serial water-vapor treatment | WRF real\*4 serial | history | identical |
| SN5A–C (short and 1 h) | Spectral nudging, dmpar water-vapor treatment | WRF real\*4 dmpar with one rank | history | identical |
| `dropin_au2dt_fp32_cpu` | AU2DT: N3 (the P4 physics) with d01 dt = 20 s, so that d02's dt is real\*4's 20 / 3 s, via the drop-in launcher | WRF real\*4 run_AU2DT_cpu_sp (d01 and d02), 3 min | history | identical |
| `real_d0_fp32_cpu{,_1h}` | D0: WRF's CONUS physics suite on P2 | WRF real\*4 run_D0_r4, 3 minutes and 1 h | history | identical |
| `real_d0r_fp32_cpu_1h` | D0R: D0 restarted at 30 min | WRF real\*4 run_D0R_r4 (1 h without a break, wrfrst at 30 min) | history | identical |
| `real_su1_fp32_cpu, real_su1_fp32_cpu_7h` | SU1: sst_update | WRF real\*4 run_SU1_r4, 3 minutes and 7 h | history | identical |
| `real_skv_fp32_cpu{,_1h}` | SKV: sst_skin 1 and tmn_update 1 on V1 | WRF real\*4 run_SKV_r4, 3 steps and 1 h | history | identical |
| `real_sku_fp32_cpu, real_sku_fp32_cpu_7h` | SKU: sst_skin 1 and tmn_update 1 on SU1 | WRF real\*4 run_SKU_r4, 3 steps and 7 h | history | identical |
| `real_skn_fp32_cpu{,_1h,_1h_rst}` | SKN: sst_skin 1 and tmn_update 1 on N3; restarted at 30 min from its own wrfrst files | WRF real\*4 run_SKN_r4, 3 parent steps and 1 h | history | identical |
| `real_tn3_fp32_cpu{,_1h}` | TN3: N3 with Thompson | WRF real\*4 run_TN3_r4, 3 parent steps and 1 h | history | identical |
| `real_tn3r_fp32_cpu_1h` | TN3R: TN3 restarted at 30 min from its own wrfrst files | WRF real\*4 run_TN3_r4 (1 h) | history | identical |
| `real_gfp4_fp32_cpu{,_1h}` | GFP4: P4 with Grell-Freitas | WRF real\*4 run_GFP4_r4, 3 minutes and 1 h | history | identical |
| `real_bmjp4_fp32_cpu{,_1h}` | BMJP4: P4 with Betts-Miller-Janjic | WRF real\*4 run_BMJP4_r4, 3 minutes and 1 h | history | identical |
| `real_m4_fp32_cpu{,_1h}` | M4: P4 with the multi-scale Kain-Fritsch | WRF real\*4 run_MSKFP4_r4, 3 minutes and 1 h | history | identical |
| `real_g3p4_fp32_cpu{,_1h}` | G3P4: P4 with Grell-3D | WRF real\*4 run_G3P4_r4, 3 minutes and 1 h | history | identical |
| `real_p4w3_fp32_cpu{,_1h}` | P4W3: P4 with WSM3 | WRF real\*4 run_W3_r4, 3 minutes and 1 h | history | identical |
| `real_p4w5_fp32_cpu{,_1h}` | P4W5: P4 with WSM5 | WRF real\*4 run_W5_r4, 3 minutes and 1 h | history | identical |
| `real_bl4_fp32_cpu{,_1h}` | BL4: P4 with BouLac | WRF real\*4 run_BL4_r4, 3 minutes and 1 h | history | identical |
| `real_rrtmp4_fp32_cpu{,_1h}` | RRTMP4: P4 with the RRTM longwave | WRF real\*4 run_RRTMP4_r4, 3 minutes and 1 h | history | identical |
| `real_ob1_fp32_cpu{,_1h}` | OB1: observation nudging | WRF real\*4 run_OB1_r4, 3 minutes and 1 h | history | identical |
| `real_fd1_fp32_cpu{,_1h}` | FD1: grid (analysis) nudging | WRF real\*4 run_FD1_r4, 3 minutes and 1 h | history | identical |
| `real_aer2_fp32_cpu{,_1h}` | AER2: P4 at 06 UTC with aer_opt 2 (the namelist's values) | WRF real\*4 run_AER2_r4, 3 minutes and 1 h | history | identical |
| `real_aer2s_fp32_cpu{,_1h}` | AER2S: aer_opt 2 with aer_type 3 and the spectral options 3 | WRF real\*4 run_AER2S_r4, 3 minutes and 1 h | history | identical |
| `real_sf1_r4_fp32_cpu{,_1h}` | SF1: surface analysis nudging (grid_sfdda 1), a drop-in run of WRF's namelist | WRF real\*4 run_SF1_r4, 3 minutes and 1 h | history | identical |
| `real_ndf_fp32_cpu{,_1h}` | NDF: the fine run on ndown.exe's files | WRF real\*4 run_NDF_r4, 3 steps and 1 h | history | identical |
| `real_ndc_fp32_cpu_1h` | NDC: the coarse run of the ndown workflow | WRF real\*4 base_NDC_r4 (1 h) | history | identical |
| `real_opa_fp32_cpu{,_6h}` | OPA: P4 with cudt 5, bldt 3, cu_rad_feedback, time_step_sound 6, dampcoef 0.3, diff_6th_opt 2, cldovrlp 4 with idcor 1 (radt 10) | WRF real\*4 run_OPA_r4, 3 steps and 6 h | history | identical |
| `real_opb_fp32_cpu{,_6h}` | OPB: P4 with bucket_mm, bucket_J, prec_acc_dt, diff_6th_opt 1, cldovrlp 3, slope_rad, topo_shading, ysu_topdown_pblmix 0, hail_opt 1, isftcflx 1, iz0tlnd 1, usemonalb, rdlai2d (radt 10) | WRF real\*4 run_OPB_r4, 3 steps and 6 h | history | identical |
| `real_opc_fp32_cpu{,_6h}` | OPC: P4 with damp_opt 0, moist / scalar_adv_opt 3, hypsometric_opt 1, o3input 0, ghg_input 0, use_mp_re 0, isftcflx 2, iz0tlnd 2, kfeta_trigger 3, topo_wind 2, slope_rad and topo_shading with shadlen 50000, output_diagnostics 1 (radt 10) | WRF real\*4 run_OPC_r4, 3 steps and 6 h | history | identical |
| `real_opd_fp32_cpu{,_1h}` | OPD: P4 with damp_opt 1, moist / scalar_adv_opt 0, h_adv_order 6, v_adv_order 4, cldovrlp 0, p_lev_diags with use_tot_or_hyd_p 1, extrap_below_grnd 2, p_lev_missing -888 | WRF real\*4 run_OPD_r4, 3 steps and 1 h | history | identical |
| `real_ope_fp32_cpu{,_1h}` | OPE: P4 with moist / scalar_adv_opt 4, icloud 0, isfflx 0 | WRF real\*4 run_OPE_r4, 3 steps and 1 h | history | identical |
| `ideal_quarter_ss_fp32_cpu{,_2h}` | em_quarter_ss: the supercell initialised by the FP32 port of WRF real\*4's ideal.exe (Kessler, diff_opt 1 / km_opt 1, hybrid_opt 0, periodic, damp_opt 3) | WRF real\*4 ideal.exe and wrf.exe, run_QSS_r4, 3 steps and 2 h | history | identical |
| `ideal_quarter_ss_k2_fp32_cpu{,_1h}` | em_quarter_ss with diff_opt 2 / km_opt 2 (TKE), isfflx 0 with tke_heat_flux / tke_drag_coefficient, tke_adv_opt 0 | WRF real\*4 ideal.exe and wrf.exe, run_QK2_r4, 3 steps and 1 h | history | identical |
| `ideal_squall2d_x_fp32_cpu{,_10m}`, `ideal_squall2d_y_fp32_cpu{,_10m}` | em_squall2d_x / _y: the 2-D squall line (Kessler, TKE, damp_opt 2, open lateral boundaries) | WRF real\*4 ideal.exe and wrf.exe (a build without nesting), run_SQX_r4, run_SQY_r4, 3 steps and 10 min | history | identical |
| `ideal_grav2d_x_fp32_cpu{,_15m}` | em_grav2d_x: the 2-D density current | WRF real\*4 ideal.exe and wrf.exe (a build without nesting), run_GRV_r4, 3 steps and 15 min | history | identical |
| `ideal_hill2d_x_fp32_cpu{,_1h}` | em_hill2d_x: flow over a bell-shaped hill | WRF real\*4 ideal.exe and wrf.exe (a build without nesting), run_HIL_r4, 3 steps and 1 h | history | identical |
| `real_opf_fp32_cpu{,_1h}` | OPF: P4 with momentum_adv_opt 3, top_lid, topo_wind 1 (VAR_SSO = VAR² in the input), Betts-Miller-Janjic with bmj_rad_feedback, opt_thcnd 2, z_lev_diags | WRF real\*4 run_OPF_r4, 3 steps and 1 h | history | identical |
| `real_opg_fp32_cpu{,_1h}`, `real_oph_fp32_cpu{,_1h}` | OPG: P4 with diff_opt 2 / km_opt 2, moist / scalar_adv_opt 2, tke_adv_opt 2, Grell-Freitas-Li with clos_choice 1; OPH: the same with moist / scalar_adv_opt 3, tke_adv_opt 4, mix_isotropic, the mix2 / mix6 switches, diff_6th_opt 2, clos_choice 4 | WRF real\*4 run_OPG_r4, run_OPH_r4, 3 steps and 1 h | history | identical |
| `real_opi_fp32_cpu{,_6h}`, `real_opj_fp32_cpu{,_1h}` | OPI: P4 with Dudhia SW and swrad_scat 1.5 (radt 10), clos_choice 7; OPJ: P4 with QNSE (sf_sfclay / bl_pbl_physics 4, mfshconv 1), clos_choice 10 | WRF real\*4 run_OPI_r4 (3 steps and 6 h), run_OPJ_r4 (3 steps and 1 h) | history | identical |
| `real_ruc6_fp32_cpu{,_1h}`, `real_pxr_fp32_cpu{,_1h}`, `real_pxm_fp32_cpu{,_1h}` | RUC6: P4 with RUC and 6 levels; PXR: P4 with the Pleim-Xiu surface layer, ACM2 and the Pleim-Xiu LSM (2 levels); PXM: PXR with pxlsm_modis_veg 1 (inputs from WRF real\*4's real.exe) | WRF real\*4 run_RUC6_r4, run_PXR_r4, run_PXM_r4, 3 steps and 1 h | history | identical |
| `real_x4o{c,d,e,f,g,h}_fp32_cpu{,_6h}` | Noah-MP with the P4 physics (radt 10): dveg 1, 3, 6, 7, 8, 9 with opt_btr 3, opt_rad 2, opt_rsf 3 / 4, opt_runsrf / opt_runsub 2, 6, 7, opt_scf 2, opt_snf 3 / 5, opt_tksno 2-5, opt_compact 1, opt_wetland 1, soiltstep 180. X4OD and X4OE set `cppwrf.allow_unverified` for opt_runsub 6 and 7 (run_X4OD_r4 also ran opt_gla 2, which acts only at glacier cells and the domain has none; X4GL's glacier cells do not reach it either: opt_gla 2 is not proven in FP32) | WRF real\*4 run_X4OC_r4 ... run_X4OH_r4, 3 steps and 6 h | history | identical |
| `real_myo3_fp32_cpu{,_1h}`, `real_myo4_fp32_cpu{,_1h}` | MYNN with bl_mynn_cloudpdf -1 / -2, sf_mynn_sfcflux_land 1, sf_mynn_sfcflux_water 0 / 2 | WRF real\*4 run_MYO3_r4, run_MYO4_r4, 3 steps and 1 h | history | identical |
| `real_oml2_fp32_cpu{,_1h}`, `real_pwp2_fp32_cpu{,_1h}`, `real_lk2_fp32_cpu{,_1h}` | OML2: the ocean mixed layer with isftcflx 1, oml_hml0 20, oml_gamma 0.2, oml_relaxation_time 3600; PWP2: the 3-D PWP ocean with isftcflx 1, omdt 3, ocean_levels 20; LK2: the lake with lakedepth_default 10 | WRF real\*4 run_OML2_r4, run_PWP2L_r4 (WRF real\*4's real.exe with 20 ocean levels), run_LK2_r4, 3 steps and 1 h | history | identical |
| `real_ob{x,y,z}_fp32_cpu{,_1h}` | OB1 with the observation-nudging options of OB2, OB3 and OB4 | WRF real\*4 run_OBX_r4, run_OBY_r4, run_OBZ_r4, 3 steps and 1 h | history | identical |
| `real_ob{w,v}_fp32_cpu{,_1h}` | OBW: OBX with the PBL nudged, so that obs_sfc_scheme_vert 1, obs_sfcfact and obs_dpsmx act (OBX switches the surface observations off); OBV: OBY with obs_nudgezmax 500, below the run's PBL tops | WRF real\*4 run_OBW_r4, run_OBV_r4, 3 steps and 1 h | history | identical |
| `real_slab0_fp32_cpu{,_1h}`, `real_ktofd_fp32_cpu{,_1h}`, `real_aer3_fp32_cpu{,_1h}` | P4 at 06 UTC (inputs from WRF real\*4's real.exe): SLAB0 with the 5-layer thermal diffusion LSM (WRF ran ifsnow 0, inert without snow cover: the case runs the default 1 and ifsnow 0 stays unproven); KTOFD with kim_tofd; AER3 with the aerosol-aware Thompson (mp_physics 28) and aer_opt 3 (run with cppwrf.allow_unverified: a model with half of gt_aod's shortwave AOD passes it, so aer_opt 3 stays unproven) | WRF real\*4 run_SLAB0_r4, run_KTOFD_r4, run_AER3_r4, 3 steps and 1 h | history | identical |
| `real_u4l_fp32_cpu{,_1h}` | U4L: U4 with use_wudapt_lcz 1 (URBPARM_LCZ.TBL) | WRF real\*4 run_U4L_r4, 3 steps and 1 h | history | identical |
| `real_x4gl_fp32_cpu{,_1h}` | X4GL: Noah-MP with the P4 physics (radt 10) and opt_gla 2 on 60 glacier cells (the highest land points of X4's wrfinput set to the ISICE category; under snow below freezing, no opt_gla 2 branch is taken: run with cppwrf.allow_unverified, opt_gla 2 stays unproven) | WRF real\*4 run_X4GL_r4, 3 steps and 1 h | history | identical |
| `real_obn_fp32_cpu{,_1h}` | OBN: N3 with observation nudging on both domains, d02 with obs_twindo 0 (domain 1's window) | WRF real\*4 run_OBN_r4, 3 steps and 1 h | both domains | identical |
| `real_w1c_fp32_cpu{,_75m}` | W1C: R3 (dry) at dt 450 s with w_crit_cfl 1.2: the vertical Courant number passes 1, so w_damping 1 and w_crit_cfl act | WRF real\*4 run_W1C_r4, 3 steps and 75 min | history | identical |
| `real_adsc_fp32_cpu{,_1h}`, `real_adsh_fp32_cpu{,_1h}`, `real_adsm_fp32_cpu{,_1h}` | ADS with domain 1's target_cfl 0.15 / target_hcfl 0.1 / target_hcfl 0.05 and min_time_step 45: the targets bind (all three set `cppwrf.allow_unverified` because min_time_step's mutant passes ADSM) | WRF real\*4 run_ADSC_r4, run_ADSH_r4, run_ADSM_r4, 3 steps and 1 h | both domains | identical |
| `real_opdm_fp32_cpu{,_1h}` | OPDM: OPD with extrap_below_grnd 1 (p_lev_missing -888 below the ground) | WRF real\*4 run_OPDM_r4, 3 steps and 1 h | history, auxhist23 | identical |
| `real_tsa0_fp32_cpu{,_1h}`, `real_tsa3_fp32_cpu{,_1h}`, `real_tsa4_fp32_cpu{,_1h}` | P4 with Thompson (mp_physics 8: QNICE / QNRAIN are WRF scalars), moist_adv_opt 1, scalar_adv_opt 0 / 3 / 4 | WRF real\*4 run_TSA0_r4, run_TSA3_r4, run_TSA4_r4, 3 steps and 1 h | history | identical |
| `real_n2s0_fp32_cpu{,_1h}` | N2S0: N1 (dry) with two-way feedback and smooth_option 0 (no mutant has failed it on its results: smooth_option 0 stays unproven, run with cppwrf.allow_unverified) | WRF real\*4 run_N2S0_r4, 3 minutes and 1 h | both domains | identical |
| `real_sn4cl_r4_fp32_cpu_100m` | SN4CL: SN4C (spectral nudging ending at 1 h, if_ramping 1, dtramp_min 30) for 100 min, through the ramp; drop-in | WRF real\*4 run_SN4CL_r4, 100 min | history | identical |
| `real_fdx_fp32_cpu{,_1h}`, `real_fdy_fp32_cpu{,_100m}` | grid nudging, drop-in runs of WRF's namelist: FDX with fgdt 2 and fgdtzero 1; FDY with if_ramping 1 and dtramp_min -30 before gfdda_end_h, sgfdda_end_h 1 | WRF real\*4 run_FDX_r4 (3 steps and 1 h), run_FDY_r4 (3 steps and 100 min) | history | identical |
| `real_p4d6c_fp32_cpu{,_1h}` | P4 with WDM6 and ccn_conc 3e8 | WRF real\*4 run_P4D6C_r4, 3 steps and 1 h | history | identical |
| `real_opk_fp32_cpu{,_1h}`, `real_opl_fp32_cpu{,_1h}` | P4D6C (WDM6's number concentrations are WRF scalars) with diff_6th_opt 2 and scalar_mix2_off (OPK) / scalar_mix6_off (OPL); OPH's WSM6 has no scalars | WRF real\*4 run_OPK_r4, run_OPL_r4, 3 steps and 1 h | history | identical |
| `real_lt1_fp32_cpu{,_1h}`, `real_lt1b_fp32_cpu{,_1h}`, `real_lt2_fp32_cpu{,_1h}`, `real_lt3_fp32_cpu{,_1h}`, `real_g3l_fp32_cpu{,_1h}` | lightning: LT1 / LT2 on P4 with do_radar_ref 1 (lightning_option 1, 2), LT1B runs with `cppwrf.allow_unverified` for iccg_method 2 (outside the Boccippio climatology's CONUS box, as every FP32 case: the prescribed ratio), flashrate_factor 0.5, lightning_dt 120 from 300 s; LT3 on P6 (option 3); G3L: P4 with Grell-3D, cugd_avedx 3 and option 11 | WRF real\*4 run_LT1_r4 ... run_G3L_r4, 3 steps and 1 h | history | identical |
| `real_gfsh_fp32_cpu{,_1h}` | GFSH: P4 with Grell-Freitas and ishallow 1 | WRF real\*4 run_GFSH_r4, 3 steps and 1 h | history | identical |
| `real_ads_fp32_cpu{,_1h}` | ADS: N3 with smooth_option 1 and the adaptive time step's target_cfl, target_hcfl, starting / max / min_time_step per domain (ADS sets `cppwrf.allow_unverified` for min_time_step) | WRF real\*4 run_ADS_r4, 3 minutes and 1 h | history | identical |
| `real_myo1_fp32_cpu{,_1h}`, `real_myo2_fp32_cpu{,_1h}` | MYO1 / MYO2: MYNN with the options of MYNNX1 / MYNNX2, cldovrlp 1 / 5, MYO2 with icloud_bl 0 and `cppwrf.allow_unverified` for bl_mynn_mixscalars 1 | WRF real\*4 run_MYO1_r4, run_MYO2_r4, 3 steps and 1 h | history | identical |
| `real_x4l_fp32_cpu{,_6h}`, `real_x4oa_fp32_cpu{,_6h}`, `real_x4ob_fp32_cpu{,_6h}` | X4L: Noah-MP with the P4 physics (radt 10); X4OA: dveg 5, opt_crs 2, opt_runsrf / opt_runsub 1, opt_rad 1, opt_alb 1, opt_tbot 1, opt_stc 2, opt_snf 4; X4OB: dveg 2, opt_sfc 2, opt_btr 2, opt_frz 2, opt_inf 2, opt_rsf 2, opt_stc 3, opt_runsrf / opt_runsub 4, opt_snf 2 (X4OB sets `cppwrf.allow_unverified` for opt_stc 3) | WRF real\*4 run_X4L_r4, run_X4OA_r4, run_X4OB_r4, 3 steps and 6 h | history | identical |
| `real_{p1,p4,n3,d0,tn3}_fp32_cpu_1h_{t2x2,t3x1}, real_{tn3r,d0r}_fp32_cpu_1h_t2x2` | P1, P4, N3, D0, TN3 as 2 x 2 and 3 x 1 tiles; TN3R and D0R as 2 x 2 tiles | the same WRF real\*4 runs (1 h) | history | identical |

The suite defines <!-- fact:fp32_cpu_cases -->384<!-- /fact --> `cpu_sp` cases, each with its `cuda_sp_id` twin; `cuda_sp_id` adds 19 cases that run P4, ICL3,
AER1, AER2 and MYNN with another form of a GPU kernel or launch selected by a run-time switch
(tests/verify/cases/87_gpu_switches.py) and, from 1.8.5, 16 cases that run ICL3, ICL2, SWI1, AER1, AER2, P4, OPA, OPB
and X4L with RRTMG shortwave's optional forms (`CPPWRF_SW_SFCDIR`, `CPPWRF_SW_REUSE`; tests/verify/cases/87_sw_speed.py),
419 in all (403 before 1.8.5). 1.8.3 makes the RRTMG shortwave gathers the build's default, so
the 1.8.3 GPU proof is a run of all 403: a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115) at `fd7c0678` passed 403/403 CUDA FP32
identity checks at tolerance 0 ([1.8.3 verification](RELEASE_NOTES.md#183-verification); ctest of the build: 107
tests, none failed, 4 skipped); after the release the same 403/403 also passed on a Colab G4 (NVIDIA RTX PRO 6000 Blackwell Server Edition, sm_120, nvcc 13.1.115). Against 1.8.2's 354, 51 case names are new and two switch arms (`_swg1` of ICL3 and
AER1, whose form is now the default) were replaced by `_swg0` arms, a net increase of 49. The [1.8.4 release proof](RELEASE_NOTES.md#184-verification) is again a run of all 403: a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115) at d1ec3dcc passed 403/403 CUDA FP32 identity checks at tolerance 0 (ctest of the build: 111 tests, none failed, 4 skipped); no sm_120 GPU ran for 1.8.4. The [1.8.6 release proof](RELEASE_NOTES.md#186-verification): <!-- fact:gpu_id_host -->an NVIDIA GeForce RTX 5070 Ti (sm_120, nvcc 13.1.115)<!-- /fact -->, <!-- fact:gpu_id_checks -->50/50<!-- /fact --> CUDA FP32 identity checks at tolerance 0: the 28 cases with Noah-MP, the only kernel of this build whose sm_120 machine instructions differ from 1.8.5's (constant tables and host code were not compared), and 22 others; the remaining 369 cases were not run for 1.8.6 and rest on the 1.8.5 proof. The [1.8.5 release proof](RELEASE_NOTES.md#185-verification): a Colab L4 (NVIDIA L4, sm_89, nvcc 13.1.115) at `83491c91` passed 419/419 CUDA FP32 identity checks at tolerance 0, the whole identity suite (ctest of the build: 114 tests, none failed, 4 skipped); no sm_120 GPU ran for 1.8.5. The [1.8.2 release proof](RELEASE_NOTES.md#182-verification): a Colab L4 run at `8196fa7f` (sm_89, nvcc
13.1.115) passed all 354 CUDA FP32 identity checks at tolerance 0, among them the 88 twins of the 1.8.2 cases (ctest
of the build: 103 tests, none failed, 4 skipped). The [1.8.1 release proof](RELEASE_NOTES.md#181-verification): a Colab T4 run at `db0d1a39` (sm_75, nvcc 13.1.115) passed 22/22 CUDA FP32 identity cases (the 18 new twins OPA, OPB, GFSH, ADS, MYO1, MYO2, X4L, X4OA, X4OB, and P4 3 steps and 1 h, NWP1 1 h, N3 3 minutes), and NWP1 1 h passed on an RTX PRO 6000 Blackwell (sm_120, nvcc 13.1.115, Modal) at `7c574eb9`; no device code changed after `db0d1a39`, and the 1.8.0 results hold for the device code 1.8.1 did not change. The [1.8.0 release proof](RELEASE_NOTES.md#180-verification): Colab A100 80 GB runs (sm_80, nvcc 13.1.115) at `de4a62d6` (241 cases), `fd22ab86` (80) and `f8bcafef` (10) passed all 248 CUDA FP32 identity checks of that version; the Colab G4 run at `0de58c78` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115), before the RRTMG longwave band-sweep default and the late FP32 and nest fixes, passed 228/228. The [1.7.4 release proof](RELEASE_NOTES.md#174-verification):
the Colab G4 run at `027eeb3b` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) passed all 176 CUDA FP32 identity
checks of that version. The 1.7.3 proof (the Colab G4 run at `a0b976b5`, RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115)
passed all 151 CUDA FP32 identity checks of that version. The 1.7.2 proof passed all 136 CUDA FP32 identity checks of that version.

The P4 references are WRF real\*4 runs made on a local Linux host, as run_P1/steps (both in fp32id_data.tar), and so
are the P6 references (fp32id2_data.tar) and the MYNN and C01 ones (fp32id3_data.tar, from the P6 real\*4 inputs;
run_C01_cpu_sp holds CCN_ACTIVATE.BIN). The CPU FP32 build of the branch base (before the MYNN and C01 changes)
differs from both 3-minute references from the first step on (MYNN: U at 19896 of 469920 points; C01: QNWFA, QNIFA
and QNWFA2D already at t = 0). The P6 run directories hold no Thompson table files (qr_acr_qg_V4.dat,
qr_acr_qsV2.dat, freezeH2O.dat): CPPWRF computes the tables as WRF real\*4 does, about three minutes at start. All 89
tables and coefficients of thompson_init were compared with WRF real\*4's in a dump; WRF v4.8.0 does not compute
t1_qg_qc, t2_qg_sd and t2_qg_me there, scheme 8 does not read them.
The references of D6 ... SLAB1 (fp32id4_data.tar) are WRF real\*4 runs made on a local Linux host from run_P4_cpu_sp's
real\*4 inputs (D6, D5, MORR, MORG, KESSKF, ACM7, Q4, DUD4), from run_P2's (T6, P7), and from real.exe real\*4 runs on
the met_em files of run_P1 (SLAB1: the 5-layer soil input), of run_P2 (G2: gwd_opt 1 writes CON, OA1-4, OL1-4;
ELVMAX = HGT + 3 VAR set in REAL, as in the FP64 G2 input) and of run_N1 (N3, MON3: both domains with the P4
physics); N1 uses run_N1's real\*4 inputs. Each case checks its configuration against the reference's namelist. The
CPU FP32 build of the branch base (ce0718d) differs from WRF real\*4 on D6 / D5 (QCLOUD at 63 points after the first
step), MORR / MORG (QICE at 52), N1 (the d01 base state PHB / MUB at t = 0) and N3; KESSKF, ACM7, Q4, T6, P7, G2,
SLAB1 and DUD4 needed no change.
The older WRF real\*4 run_P4 of port_fp32r4_data.tar, the reference of the fast CUDA FP32 case `real_p4_fp32_1h`,
differs from a rerun of the same `wrf.exe` with the same inputs and namelist here from the first 10 minutes on
(U at 176903 of 469920 points), with or without glibc's FMA variants; it was made by another run of WRF real\*4 and
is not used for the CPU FP32 cases.
The LK1 / U4 and LKN3 / LKN3M / UCN3 references (v17fp32lu_data.tar) are WRF real\*4 runs of wrfref (flavor r4) from
P4's and N3's real\*4 inputs with the lake model or the UCM switched on (U4 / UCN3 with SF_URBAN_PHYSICS = 1 in the
inputs and WRF 4.8.0's URBPARM.TBL; LKN3M with the nest's LAKEMASK changed as in the FP64 case).
The N3T20 reference (fp32nb_data.tar) is a WRF real\*4 run of wrfref (flavor r4) on N3T's real\*8 inputs with every
double rounded to float (the same input files for both models). WRF divides a nest's REAL grid%dt from its parent's
REAL grid%dt (set_timekeeping.F:368) while its clock steps by the exact fraction: with d01 dt 20 s and ratios 3, 3,
d03's grid%dt is real(real(20 / 3) / 3), one ulp from real(20 / 9). The FP32 build runs such a nest's model with
WRF's grid%dt and keeps the exact step for the clock, alarms and step counts (it refused these nests before).
The N3E5 reference (epssm32_data.tar, release data-v3) is the same WRF real\*4 setup with epssm 0.1 / 0.1 / 0.5 (1 h).
Rounded real\*8 inputs also showed that a nest's start must take its base state (mub, phb, pb, alb, and adjust_tempqv's
mub_save) from start_domain's recomputation from the terrain, as WRF's med_initialdata_input does, not from the
wrfinput file's MUB / PHB / PB / ALB (equal only for inputs of a real.exe of the same precision).
The lake model and the UCM needed no change. WRF real\*4 vectorises lakeini's soil conductivity loop 4 iterations per
vector (levels 1 to 8 in libmvec's 2-lane pow, levels 9 and 10 in the scalar pow; the -r8 build has all 10 in vector
lanes), but for every soil category the double results lie at least 775373 double ulps from a float rounding
midpoint, so both give the same REAL.
The RUC4 / N18 / P3MP and RUCN3 / NSN3 / P3N3 references (v17fp32s_data.tar) are WRF real\*4 runs of wrfref (flavor
r4) from P4's real\*4 inputs (RUC4: real.exe real\*4 on N3's met_em files, whose d01 is P4's domain) and from N3's.
Before them the CPU FP32 build differed: P3 in cons3 / cons7 (gfortran folds (25.e-6)**3 and (5.e-6)**3 in the
literal's kind, and float(the -r8 fold) is 1 ulp off), NSSL in 19 module PARAMETERs and 10 literal powers of the
same kind (the column test tests/phys/mp_nssl with WRF_R4_DIR, against a gfortran real\*4 dump of every module
constant), in its five vectorised pows (real\*4 calls _ZGVbN4vv_powf there as -r8 calls the 2-lane pow) and in
MAX / MIN with a literal: gfortran moves the constant to the second operand, so a -0.0 against 0.0 (and a NaN)
gives the constant whichever side the source writes it on (QNCCN at a few points after 10 minutes). RUC needed no
change; its wrfrst TSNAV differs where WRF reads the uninitialised local ILNB (thin snow, src/phys/lsm_ruc/ruc.hpp).

The platform is x86-64 Linux. The references are WRF real\*4 runs on Debian 13, against its glibc 2.41's libm and
libmvec; WRF real\*4 is built with gfortran 14.2 `-O2 -ftree-vectorize -funroll-loops` (SSE2, its configure default),
CPPWRF with GCC and the suite's flags (`-march=skylake`, `CPPWRF_NATIVE=OFF` in CI). The functions CPPWRF ports are
sequences of IEEE operations (expf, logf, sinf, cosf); glibc's powf starts from the SSE `rcpps` estimate, which
differs between Intel and AMD, and the port reads Intel's values from a table instead of executing `rcpps`, so CPPWRF
reproduces the references (made on Intel) on either vendor's CPUs.

### Independent of the host's libm

glibc's float functions differ between versions: 2.40 and 2.41 replaced several with CORE-MATH's correctly rounded
ones, and a CPU FP32 build on Ubuntu 24.04 (glibc 2.39) calling its own libm differed from WRF real\*4 from t = 0 (P1:
W at 204905 of 476595 points, 1 ulp). The FP32 builds therefore do not call libm's float functions: the executables
`cppwrf` of an FP32 build (CPU, and the host code of the CUDA builds) and `cppwrf_real` and `cppwrf_ndown` (its
`--precision float`) of every x86-64 build define them
(src/core/glibc_mathf_host.cpp), so every call in the program, `std::exp(float)`, `libm::exp(float)`, the scalar
iterations of the vectorised loops, the `sincosf` g++ makes of a sinf and a cosf of one argument, table and
initialisation code, computes glibc 2.41's result (src/core/glibc_mathf.hpp):

| Function | glibc 2.41's implementation | Proof against glibc 2.41 (every float input) |
|---|---|---|
| expf, logf, powf, sinf, cosf | the FMA variants libm's ifuncs select (`__expf_fma`, ...), from libm's machine code | 0 differ (powf: 2^32 pairs + special values) |
| sincosf | sinf's and cosf's results | 0 differ |
| atanf, atan2f, tanf, tanhf, log10f, asinf, acosf, sinhf, erff, tgammaf | CORE-MATH (generic C, no FMA variants) | 0 differ (atan2f: 2^32 pairs + special values) |

tools/glibc_mathf_proof.cpp makes the comparison (also built without `-march`, where `fma()` is libm's exact fma: the
same results); the libm compared is Debian's 2.41-12, whose sinhf takes the CORE-MATH exceptional case
x = 0x1.250bfep-11 that the 2.41 tarball's code misses (the port follows the libm). The ctests `fp32_host_libm`, `fp32_host_libm_real`
and `fp32_host_libm_ndown` check that `cppwrf`, `cppwrf_real` and `cppwrf_ndown` import none of these functions and no libmvec vector variant of them (`nm -D --undefined-only`). Calls with constant arguments are folded by
g++ (correctly rounded) as before. Still libm's: sqrtf, fmodf, roundf, lroundf, llroundf, fminf, fmaxf, strtof
(exact or correctly rounded by definition, the same in every version), and the double functions (exp, log, pow, sin,
cos, atan, tanh, log10, tgamma, the complex cabs / clog / csqrt of the radar reflectivity, libmvec's 2-lane exp and
pow), which the FP64 builds call as well. The FP64 builds are unchanged.

## GPU: the identity build

`cmake -DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF` (`CPPWRF_CUDA_FP32_IDENTITY=ON` by default; passing it explicitly
is also accepted) builds a CUDA FP32 binary whose results are the CPU FP32 build's, bit for bit (and so WRF real\*4's
on the cases above). It differs from the opt-in fast CUDA FP32 build (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`) in:

- arithmetic: `--fmad=false` in every kernel (no fused multiply-add contraction), `--ftz=false --prec-div=true
  --prec-sqrt=true` stated explicitly;
- math functions on the device: glibc's scalar float functions as Debian's glibc 2.41 computes them on CPUs with
  FMA (src/core/glibc_mathf.hpp: expf, logf, powf, sinf, cosf transcribed from libm's FMA variants with their
  fused multiply-adds as fma(); atanf, atan2f, tanf, tanhf, log10f, asinf, acosf, sinhf, erff, tgammaf from
  CORE-MATH's correctly rounded sources; the same functions as the host's, section
  [Independent of the host's libm](#independent-of-the-hosts-libm)),
  glibc's double functions and libmvec's 2-lane double functions as in the CUDA FP64 build
  (src/core/glibc_math.hpp), and libmvec's 4-lane float functions (src/core/libmvec_f4.hpp) with the CPU build's
  lane rule (iterations 0 .. 4*(n/4)-1 of the loop vectorised, the rest scalar);
- sums: `Reducer::sum` (the `diag.csv` masses and energy) adds each level in the CPU build's (j, i) order, one
  thread per level.

- kernel and launch forms: with every operation rounded on its own (`CPPWRF_LOCAL_ROUNDING`, src/core/precision.hpp)
  the identity build also takes the forms that keep or precompute values (the acoustic step's three precomputing
  forms, the large step's gather, lean YSU, the Kain-Fritsch sweep forms), the split and batched paths
  (`CPPWRF_SPLIT_PATHS`: WSM6 column stages, batched launches, the KF / MYJ / QNSE / EDKF column buffer, Kain-Fritsch
  on a side stream), the RRTMG longwave band sweep with the g-points in registers (`CPPWRF_LW_BANDSWEEP` default 2)
  and, since 1.8.3, the RRTMG shortwave g-point kernel with layer-chunk gathers and a 16 KB launch pad
  (`CPPWRF_SW_GATHER` default 1, `CPPWRF_SW_GPOINT_PAD` default 16; both set to `0` restore the earlier form, the same bits, ctest
  test_sw_gather); the fast build keeps the forms it had. The suite's tolerance-0 checks below are run with the identity build's forms.

Proof:

- tools/glibc_mathf_proof.cpp: the ports against the system libm, every float input of expf, logf, sinf, cosf,
  atanf, tanf, tanhf, log10f, asinf, acosf, sinhf, erff, tgammaf and sincosf and 2^32 pseudo-random powf and atan2f
  pairs plus special values: 0 differ.
- tools/glibc_mathf_proof_cuda.cu: the device against the host, every float input of the same functions and of the
  4-lane expf, logf, sinf, cosf, atanf, and 2^32 pairs of the scalar and the 4-lane powf: 0 differ (RTX 2060, sm_75);
  tanf (every input) and atan2f (2^32 pairs) likewise (`proof_cuda 32 tanf,atan2f`), and asinf, acosf, sinhf, erff,
  tgammaf (every input, `proof_cuda 32 asinf,acosf,erff,tgammaf,sinhf`).
  tests/unit/test_glibc_mathf.cpp repeats both checks on a sample in every build (the device part in CUDA builds).
- The suite's backend `cuda_sp_id` (`tests/verify/wrf_suite.py --cuda-sp-id BIN`) runs every `cpu_sp` case on the
  GPU (names `..._cuda_id...`, e.g. `real_p4_fp32_cuda_id_1h`) against the same WRF real\*4 references at tolerance 0.
  See [STATUS.md](STATUS.md) for current results. In v1.8.2 the Colab L4 run at `8196fa7f` (sm_89, nvcc 13.1.115) passed all 354 checks (the 88 new twins and the
  suite). v1.8.1: the Colab T4 run at `db0d1a39` (sm_75, nvcc 13.1.115) passed 22/22 (the 18 new twins and 4 existing cases), and NWP1 1 h passed on an RTX PRO 6000 Blackwell (sm_120, Modal) at `7c574eb9`. v1.8.0: the Colab A100 runs at `de4a62d6`, `fd22ab86` and `f8bcafef` (sm_80, nvcc 13.1.115) passed all 248 checks; the Colab G4 run at `0de58c78` (sm_120), before the late fixes, passed 228/228. v1.7.4: the Colab G4 run at `027eeb3b` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) passed all 176 checks. v1.7.3: the Colab G4 run at `a0b976b5` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) passed all 151 checks. The v1.7.2 GCP G4 run at `2cfc7559` (RTX PRO 6000 Blackwell, sm_120, nvcc 13.1.115) passed all 136 checks; the v1.6.2
  run at `bc9d2b4d` passed 63.
  Earlier verified cases on an RTX 2060 (sm_75) included: P1 and P4 (3 minutes with history every step, and 1 h), P2, P3, P9, NMP1
  (1 h), P6, MYNN and C01 (3 minutes and 1 h), and D6, D5, MORR, MORG, G2, N1, N3, MON3, KESSKF, ACM7, Q4, T6, P7,
  SLAB1, DUD4 (3 minutes and 1 h). T6 (Tiedtke's tan) and G2 (GWDO's atan2) differed after 30 / 60 minutes while the
  device took CUDA's tanf / atan2f; the CORE-MATH ports (glibc 2.41's are the same correctly rounded functions) fixed
  them.
- Earlier, before these schemes had WRF real\*4 references (all have them now, in the table above: P4 (WSM6), MYNN,
  MORR, P4W5, KESSKF, ACM7, M4, DUD4, BL4, P9 (MYJ / Eta)), the identity build against the CPU FP32 build (P4's inputs,
  3 minutes, every model state variable of every step and the `diag.csv` sums): identical for P5 (WSM6), MYNN (Thompson, MYNN surface
  layer and PBL), Morrison, WSM5, Kessler + Kain-Fritsch, ACM2 with the Pleim-Xiu surface layer, multi-scale
  Kain-Fritsch, Dudhia shortwave, BouLac and MYJ / Eta surface layer configurations (configs/real_p5_r8.ini,
  real_mynn_r8, real_morr_r8, real_p4w5_r8, real_kesskf_r8, real_acm7_r8, real_m4_r8, real_dud_r8, real_bl4_r8,
  real_f2_r8).

Cost (RTX 2060, sm_75, P4 10 steps, `CPPWRF_KTIME=1`; one machine, indicative only): kernel time 0.98 s
fast, 1.00 s identity (+3 %); the stepping time without KTIME 0.98-1.06 s against 1.01 s, within the run-to-run
spread. By kernel group (fast -> identity, ms over the 10 steps): RRTMG LW 626 -> 634 (its batch kernels have
`--fmad=false` in the fast build already), dynamics 178 -> 185, WSM6 45 -> 50, Kain-Fritsch 23 -> 27, YSU 26.6 ->
27.1, Noah and the surface layer 2.8 -> 4.5. GPUs with a larger share of time in FMA-heavy kernels, or with slow
FP64 (the glibc ports compute in double), pay more.

In the v1.3.0 paper benchmark (`9f9bb77`, Colab G4), the identity build takes 2.1 to 18.0 % longer in steady stepping
than the fast build (identity time / fast time - 1). The history-off `step_s` medians in `runs.csv` and `summary.json`
give these steady stepping times in seconds per simulated hour (fast / identity): C1 0.46 / 0.54, C2 2.78 / 2.84,
C3 1.61 / 1.71, C4 3.32 / 3.80. The identity build is the default from 1.3.0.

## How it is proven

- The suite's backend `cpu_sp` (`tests/verify/wrf_suite.py --cpu-sp BIN`) runs these cases at tolerance 0 against
  the WRF real\*4 history files; each case also checks the configuration against WRF's namelist. CI runs them when
  cppwrf-data builds the FP32 binary as well (a second CMake build with `-DCPPWRF_DOUBLE=OFF`).
- Each change was found by checkpoint dumps: a WRF real\*4 `wrf.exe` linked from copies of solve_em.F and
  module_first_rk_step_part1.F with dumps at one time step (the WRF tree is untouched), against CPPWRF's
  `CPPWRF_VM_DUMP` / `CPPWRF_VM_DUMP_STEP` dumps of the same arrays, compared bit for bit up to the first differing
  checkpoint.
- WRF's vectorised loops call glibc's 4-lane SSE4 float functions (`_ZGVbN4v_expf`, `_ZGVbN4v_logf`,
  `_ZGVbN4v_sinf`, `_ZGVbN4v_cosf`, `_ZGVbN4v_atanf`, `_ZGVbN4vv_powf`) for iterations 0 .. 4*(n/4)-1 and scalar libm for the rest
  (gfortran's `-fopt-info-vec` lists the loops). src/core/libmvec_f4.hpp ports them lane by lane from glibc's
  sources, with tables generated by tools/libmvec_f4_tables.py; tests/unit/test_libmvec_f4.cpp checks them against
  the system libmvec (`test_libmvec_f4 all`: expf, logf, sinf, cosf and atanf over all 2^32 inputs, 0 differ).
  `vm::exp / log / pow / sin / cos / atan (float, i, n)` choose the
  vector or the scalar function by the loop index as WRF's loop does.
- Init-time constants are compared with WRF real\*4's module variables directly: a small program calls WRF real\*4's
  wdm6init / wdm5init (63 / 25 variables, hail_opt 0 and 1) and MORR_TWO_MOMENT_INIT (87 variables, morr_rimed_ice
  0 and 1) from the real\*4 build's libwrflib.a and prints them next to CPPWRF's Wdm6Params<float> /
  MorrisonParams<float>: 0 differ. gfortran folds a constant expression in the build's REAL, each operation rounded
  and powers correctly rounded: r0**3., (dimax/dicon)**2, dimax**8, (24.)**(.3333333), (actr\*1.E-6)**3, (10.E-6)**3
  ... are the binary32 results, not the real\*8 values rounded to float.
- Nests: start_em's base state for max_dom > 1 (pb, t_init, alb from MUB; phb of the first pass), blend_terrain,
  adjust_tempqv, the press_adj of the nest's mu, copy_fcn's feedback average (cfld += 1./REAL(n) * nfld), sm121 and
  smdsm in REAL; the nest's lateral tendencies keep WRF's REAL\*8 rdt (already so).
- Values WRF real\*4 stores in REAL are rounded where WRF rounds them (base state, lateral boundary coefficients,
  Noah init, history T, WSM6's mp_wsm6_init products, the MYNN surface layer's psi tables (entry 0 a constant, 1 ..
  1000 four lanes at a time; powf(x, 0.5) in the scalar fallback), MYNN-EDMF's vectorised plume powers, R_v/R_d of moist_physics_prep_em, Thompson's REAL constants,
  gamma coefficients and the REAL subexpressions of its table builders, ...): a constant WRF folds
  in REAL (r_v/r_d is 1 ulp below the double quotient rounded to float) or a product it evaluates in REAL from left
  to right; the FP64 build keeps its code path unchanged (`if constexpr` on the real type), and
  FP64 results are checked byte for byte against main.
- Decimal constants: gfortran rounds a REAL literal once, decimal to binary32; CPPWRF's `real(c)` of a double
  literal rounds twice (decimal to binary64 to binary32), which gives the neighbouring float for a decimal whose
  nearest double is exactly halfway between two floats. tools/fp32_double_rounding.py checks every decimal literal of
  src/ (ctest `fp32_double_rounding`, `-L unit`): none rounds differently. Tables WRF READs into REAL (LANDUSE.TBL,
  SOILPARM / VEGPARM / GENPARM.TBL for Noah and RUC, URBPARM.TBL, the CAM ozone files, P3's itab) are converted with
  strtof in FP32 builds (src/core/parse_real.hpp), as libgfortran does; values WRF reads into double precision
  (CAMtr_volume_mixing_ratio, P3's itabcoll through dp_dum1 / dp_dum2) keep strtod. `--data PATH` checks text files
  read through a double: no value of WRF v4.8.0's run directory, of data/ or of the reference runs' namelists
  rounds differently.

## What is not identical yet

- **Known limitation (rule: verified = active case + failing mutant).** A value counts as verified only when a suite
  case reaches the code the value selects and a mutant of the value makes that case fail. In 1.8.2 the FP32 builds
  accepted 16 values without an active suite case; 1.8.3 adds targeted FP32 cases for several of them and returns the values
  that stay unproven to the `--unproven` lists (refused without `cppwrf.allow_unverified`). See
  [STATUS](STATUS.md) for the FP64 rows the suite runs without reaching their code and
  [the FP32 option rule](USER_GUIDE.md#option-values-of-the-fp32-builds) for the current FP32 refusals.
- The opt-in fast CUDA FP32 build (`-DCPPWRF_CUDA_FP32_IDENTITY=OFF`): FMA contraction and CUDA's math library; it
  stays measured in [FP32_ACCURACY.md](FP32_ACCURACY.md). The default identity build covers the cases above only; hypotf (no FP32
  code calls it) is CUDA's on its device (the optional radar reflectivity's complex logarithm is glibc's port there, as
  in the FP64 build).
- Schemes and options other than those of the cases above are not checked against WRF real\*4: aerosol-aware Thompson
  (mp_physics 28) with wif_input_opt 2 (wif_input_opt 1 is TAN3W's), the MYNN values without a case above
  (bl_mynn_edmf_mom 0, MYNN under SPP's spp_pbl patterns; MYNNX1's / MYNNX2's options are
  MYO1's / MYO2's), WDM6 with hail_opt 1, the other microphysics, cumulus, PBL, surface and radiation schemes,
  nests other than N1 / N3 / MON3 / MV1 / MV2 / VX1 / VX2, the N3 physics variants above, N3T20 and N3E5 (other three-domain
  configurations, vertical refinement), restarts other than those of LINN3R / D6N3R / TAN3R / TAN3WR / TN3R / NMPN3R / RUCN3R / NSN3R /
  P3N3R / LKN3R / FEN3R / N3T20R / PLK2N3R / RUC4 / N18 / P3MP / LK1 / FER1 / OML1 / PWP1 / SMS1 / D0R / SKN / BP4R / U4R / UCN3R / STAR (TN3R and D0R also as 2 x 2 tiles) and U4, BP4 and BM4 resumed from their native restart files; P3 with mp_physics 51 and NSSL with mp_physics 17 (column tests only). Each needs
  the same work: its WRF real\*4 reference, the dumps, its vectorised loops, its REAL constants.
- The lake model and the UCM in FP32: the cases above run at night (00-01 UTC, no shortwave on any lake or urban
  point) over lakes without snow (in LKIN / LKINO the input's sea ice at lake points, which the lake model turns into
  open water at its start), with the Noah LSM and either URBPARM.TBL or, for U4L on one domain, URBPARM_LCZ.TBL
  (`use_wudapt_lcz = 1`). The UCM's daytime shortwave
  and shadow branches, frozen or snow-covered lakes (phase change, the snow
  layers) and the lake model with Noah-MP are not checked against WRF real\*4 (the FP64 build checks them: U4L,
  LK3, LKV, LKN and the column tests). On nests the FP32 build refuses the lake model over an LSM other than Noah.
- WSM6's radar reflectivity (do_radar_ref 1) in FP32 is compared with WRF real\*4 on P4's 44 mass levels only (NWP1):
  WRF real\*4 runs refl10cm_wsm6's final log10 loop four levels at a time (two 2-lane libmvec log10 calls) and the
  last nz mod 4 levels with the scalar log10, and CPPWRF does the same (src/phys/mp_wsm6/wsm6.hpp), but with 44 levels
  there is no remainder: a grid whose nz mod 4 is 1, 2 or 3 runs the scalar levels without a real\*4 comparison (the
  FP64 radar column test, tests/phys/mp_radar, covers 41 levels against WRF -r8 -double-8; no real\*4 radar column test
  runs in CI: it has no real\*4 WRF objects).
- Other compilers or libm versions for WRF real\*4 (Intel, AVX2 builds use the 8-lane functions): not covered; the
  references are WRF real\*4 built against glibc 2.41, and CPPWRF computes glibc 2.41's float functions itself on any
  x86-64 host (other architectures are not verified).
