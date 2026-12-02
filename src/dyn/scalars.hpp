// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <memory>
#include <vector>
// Scalar transport (moist species and passive tracers), WRF solve_em scalar section:
// rk_scalar_tend (advect_scalar / advect_scalar_pd with the acoustic-step-averaged mass fluxes
// ru_m, rv_m, ww_m; stage-1 diffusion into *_tendf) followed by rk_update_scalar
// (and rk_update_scalar_pd for moist_adv_opt = 1 and 2; advect_scalar_mono for 2). TN section 3.1.3 / 4.1.
#include "dyn/large_step.hpp"
#include "dyn/state.hpp"

namespace cppwrf::dyn {

struct ScalarParams {
  int moist_adv_opt = 1;     // WRF default 1. 0 = original (advect_scalar), 1 = positive definite (advect_scalar_pd),
                             // 2 = monotonic (advect_scalar_mono), 3 = WENO (advect_scalar_weno), 4 = positive-
                             // definite WENO (advect_scalar_wenopd); 1..4 act on the last RK stage only
  int scalar_adv_opt = 1;    // same for passive tracers (WRF scalar_adv_opt / tracer_adv_opt)
  int tke_adv_opt = 1;       // WRF tke_adv_opt (default 1 = positive definite)
  bool any(int opt) const { return moist_adv_opt == opt || scalar_adv_opt == opt || tke_adv_opt == opt; }
  int h_adv_order = 5, v_adv_order = 3;
  int zadvect_implicit = 0;  // WRF zadvect_implicit: 1 = IEVA on the last RK stage (rk_scalar_tend; src/dyn/ieva.hpp)
};

class LateralBC;

class DiffusionDriver;

class ScalarTransport {
 public:
  ScalarTransport(const Grid& g, const ScalarParams& p);
  // One RK stage, after small_step_finish. Uses s.ru_m, s.rv_m, s.ww_m, s.muts (end of stage),
  // s.mu_1, s.mu_2, s.alt, s.mut; updates s.q_2 from s.q_1. rk = 1..3, dt_rk = stage length.
  void run_stage(State& s, Tendencies& t, const BaseState& b, int rk, real dt_rk);
  const ScalarParams& params() const { return p_; }
  void set_lateral_bc(const LateralBC* bc) { bc_ = bc; }
  void set_diffusion(const DiffusionDriver* d) { dd_ = d; }
  // RQVFTEN = qv advection tendency * msfty (set_tend in rk_scalar_tend); nullptr: off
  void set_qv_forcing(Field3* f) { qvf_ = f; }
  // the work fields of n_scalars species (allocated before the time step that needs them, not inside it)
  void reserve(int n_scalars);
  static constexpr int kBatch = 8;  // species per launch

 private:
  Grid g_;
  ScalarParams p_;
  const LateralBC* bc_ = nullptr;
  const DiffusionDriver* dd_ = nullptr;
  Field3* qvf_ = nullptr;
  std::unique_ptr<Field3> dbg_qvf_;  // debug (CPPWRF_VM_DUMP): qv advection tendency sink
  struct Work {  // one species of a batch
    Field3 q_new, scale;
    Field3 dhx, lox, dhy, loy, dhz, loz;  // advect_scalar_pd / _mono face fluxes (high - low, low)
    std::unique_ptr<Field3> scale_in;     // advect_scalar_mono: scale_in (scale holds scale_out); only with option 2
    Work(const Grid& g, bool mono);
  };
  enum class Mode { Plain, PD, Mono, Weno, WenoPD };
  std::vector<std::unique_ptr<Work>> work_;  // min(n_scalars, kBatch)
  struct IevaWork;                           // rk_scalar_tend's wwE, wwI (zadvect_implicit > 0)
  std::shared_ptr<IevaWork> ieva_;
  bool ieva_on_ = false;                     // this stage runs IEVA (the last one)
  void update(State& s, Tendencies& t, const BaseState& b, const std::vector<int>& ns, Mode mode, int rk, real dt_rk);
};

}  // namespace cppwrf::dyn
