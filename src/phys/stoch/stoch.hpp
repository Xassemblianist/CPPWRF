// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Stochastic perturbation schemes of WRF v4.8.0 (dyn_em/module_stoch.F; Berner et al.): the spectral pattern
// generators of SKEBS (skebs = 1: streamfunction and potential temperature forcing), SPPT (sppt = 1), the random
// perturbation field (rand_perturb = 1) and the stochastic parameter perturbations (spp_conv / spp_pbl / spp_lsm), for
// domain 1 of a run, as WRF's serial build computes them:
//   INITIALIZE_STOCH (start_em) -> init(); RAND_PERT_UPDATE of first_rk_step_part2 (every step, RK stage 1) -> step();
//   UPDATE_STOCH_TEN (SKEBS) and perturb_physics_tend (SPPT) after update_phy_ten: the model's kernels
//   (src/phys/driver/stoch_coupling.cpp) on the fields step() fills.
// Everything is REAL (float): WRF's default real*4 build is the reference. Its -r8 build passes its promoted REAL /
// COMPLEX arrays (8 / 16 bytes) to FFTPACK5's cfft1i / cfft1b, which declare real(kind=4) / complex(kind=4)
// (external/fftpack/fftpack5/cfft1b.F:84-90): the transforms there read and write half of each value, so no -r8
// reference exists and the FP64 build refuses the schemes.
// The pattern state is advanced on the host, serially and in WRF's order: gfortran's RANDOM_SEED / RANDOM_NUMBER
// (libgfortran 14's xoshiro256**, below), UPDATE_STOCH's Gaussian noise, the AR(1) update of the spectral
// coefficients, the vertical structure, then FFTPACK5's complex backward transforms along x and y on every level
// (src/phys/fdda/fftpack5.hpp, the generated port of WRF's FFTPACK5) and the cutoff. WRF's module SAVE state (WSAVE1,
// WSAVE2, the wave numbers) is per object here.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace cppwrf::phys::stoch {

// libgfortran's RANDOM_NUMBER / RANDOM_SEED (GCC 9 and later, gfortran 14.2: libgfortran/intrinsics/random.c):
// xoshiro256**, a seed of 8 default integers. put: the seed's 32-bit words in reverse order as the 4 state words,
// XORed with libgfortran's keys (scramble_seed); get: the inverse. random_r4: the upper 32 bits of the next output, its
// upper 24 bits times 2**-32.
class GfortranRandom {
 public:
  static constexpr int kSeedSize = 8;  // RANDOM_SEED(SIZE=...)
  void put(const std::int32_t* seed);
  void get(std::int32_t* seed) const;
  float r4();
  std::uint64_t next();

 private:
  std::uint64_t s_[4] = {};
};

// The namelist options of &stoch for domain 1 (Registry registry.stoch; defaults as WRF's), check_a_mundo applied:
// spp = 1 sets spp_conv / spp_pbl / spp_lsm, stoch_force_opt = 1 sets skebs, stoch_vertstruc_opt = 1 sets
// skebs_vertstruc.
struct StochOptions {
  int skebs = 0, sppt = 0, rand_perturb = 0, spp_conv = 0, spp_pbl = 0, spp_lsm = 0;
  int nens = 1;
  int skebs_vertstruc = 0, sppt_vertstruc = 0, rand_pert_vertstruc = 0;
  int vertstruc_spp_conv = 0, vertstruc_spp_pbl = 0, vertstruc_spp_lsm = 0;
  float tot_backscat_psi = 1.0E-05f, tot_backscat_t = 1.0E-06f;
  float ztau_psi = 10800.0f, ztau_t = 10800.0f;
  float rexponent_psi = -1.83f, rexponent_t = -1.83f;
  int kminforct = 1, lminforct = 1, kmaxforct = 1000000, lmaxforct = 1000000;
  int iseed_skebs = 811, iseed_sppt = 53, iseed_rand_pert = 17, iseed_spp_conv = 171, iseed_spp_pbl = 217,
      iseed_spp_lsm = 317;
  float gridpt_stddev_sppt = 0.5f, stddev_cutoff_sppt = 2.0f, lengthscale_sppt = 150000.0f, timescale_sppt = 21600.0f;
  float gridpt_stddev_rand_pert = 0.03f, stddev_cutoff_rand_pert = 3.0f, lengthscale_rand_pert = 500000.0f,
        timescale_rand_pert = 21600.0f;
  float gridpt_stddev_spp_conv = 0.3f, stddev_cutoff_spp_conv = 3.0f, lengthscale_spp_conv = 150000.0f,
        timescale_spp_conv = 21600.0f;
  float gridpt_stddev_spp_pbl = 0.15f, stddev_cutoff_spp_pbl = 2.0f, lengthscale_spp_pbl = 700000.0f,
        timescale_spp_pbl = 21600.0f;
  float gridpt_stddev_spp_lsm = 0.3f, stddev_cutoff_spp_lsm = 3.0f, lengthscale_spp_lsm = 50000.0f,
        timescale_spp_lsm = 86400.0f;
  bool any() const { return skebs || sppt || rand_perturb || spp_conv || spp_pbl || spp_lsm; }
  bool spp_on() const { return spp_conv || spp_pbl || spp_lsm; }
};

// One spectral pattern: SETUP_RAND_PERTURB's amplitudes and UPDATE_STOCH's coefficients and seed.
struct Pattern {
  std::vector<float> amp, forcc, forcs;  // SP_AMP, SPFORCC, SPFORCS (ide x jde, Fortran order)
  float alph = 0;                        // ALPH (1 - the AR(1) coefficient)
  std::array<std::int32_t, GfortranRandom::kSeedSize> seed{};  // ISEEDARR_*
};

class StochPhysics {
 public:
  // the domain's staggered extents ide = e_we, jde = e_sn, nsl = num_stoch_levels = e_vert (check_a_mundo), WRF's
  // integer time_step, dx, dy; start: the run's start_year, start_month, start_day, start_hour (rand_seed)
  StochPhysics(const StochOptions& o, int ide, int jde, int nsl, int time_step, float dx, float dy,
               std::array<int, 4> start);
  // INITIALIZE_STOCH on domain 1 (start_em). restart: a run resumed from WRF's restart file, whose spectral
  // coefficients and seeds load_restart() gave (hrrr_cycling = .true., WRF's default: no new seeds, no spin-up)
  void init(bool restart);
  // first_rk_step_part2's RAND_PERT_UPDATE calls of one step (domain 1, before calculate_phy_tend)
  void step();

  const StochOptions& options() const { return o_; }
  int ide() const { return ide_; }
  int jde() const { return jde_; }
  int nsl() const { return nsl_; }
  // the grid-point fields (ide x nsl x jde, i + ide * (k + nsl * j), 0-based): RU_TENDF_STOCH, RV_TENDF_STOCH,
  // RT_TENDF_STOCH (skebs), RSTOCH (sppt), RAND_PERT (rand_perturb), PATTERN_SPP_CONV / _PBL / _LSM (spp)
  std::vector<float> ru_tendf_stoch, rv_tendf_stoch, rt_tendf_stoch, rstoch, rand_pert, pattern_spp_conv,
      pattern_spp_pbl, pattern_spp_lsm;
  // VERTSTRUCC, VERTSTRUCS (ide x nsl x jde as above; WRF's ikj arrays over kms:kme), VERTAMPT, VERTAMPUV (nsl)
  std::vector<float> vertstrucc, vertstrucs, vertampt, vertampuv;
  // SKEBS: streamfunction (SPSTREAM*), temperature (SPT*); SPPT (SPPT*); RAND_PERTURB (SP*); spp_conv / pbl / lsm
  // (SP*2, SP*3, SP*4). Seeds: SKEBS's in psi.seed (ISEEDARR_SKEBS, shared by both)
  Pattern psi, t, sppt, rand, spp_conv, spp_pbl, spp_lsm;
  // a field of the restart / history stream by its WRF name (2-D: ide x jde; 3-D: ide x nsl x jde; seeds: 8 ints as
  // floats); null when this configuration does not carry it
  const std::vector<float>* field(const std::string& wrf_name) const;
  std::vector<float>* field(const std::string& wrf_name);
  Pattern* pattern_of_seed(const std::string& wrf_name);  // ISEEDARR_SKEBS ... ISEEDARRAY_SPP_LSM
  bool restart_seeded = false;

 private:
  StochOptions o_;
  int ide_, jde_, nsl_, time_step_;
  float dx_, dy_;
  std::array<int, 4> start_;
  int lensav_ = 0;
  std::vector<float> wsave1_, wsave2_;
  std::vector<int> wavenumber_k_, wavenumber_l_;
  std::vector<float> rand_real_, rand_imag_;  // RAND_REAL, RAND_IMAG (ide x nsl x jde)
  int kmaxforcth_ = 0, lmaxforcth_ = 0;       // grid%KMAXFORCTH / LMAXFORCTH (set by SETUP_RAND_PERTURB)

  void rand_seed(int iseed1, Pattern& p) const;
  void setup_rand_perturb(char variable, int vertstruc, Pattern& p, std::vector<float>& vertamp, float gridpt_stddev,
                          float l_rand_perturb, float tau_rand_perturb, float tot_backscat, float ztau,
                          float rexponent);
  void update_stoch(Pattern& p, std::array<std::int32_t, 8>& seed);
  void rand_pert_update(char variable, Pattern& p, std::array<std::int32_t, 8>& seed, int vertstruc,
                        std::vector<float>& rand_pert, float thresh_fact, float gridpt_stddev,
                        const std::vector<float>& vertamp);
  void fftback_x();
  void fftback_y();
};

}  // namespace cppwrf::phys::stoch
