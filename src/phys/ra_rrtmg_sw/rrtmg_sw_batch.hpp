// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once
// RRTMG_SWRAD for all columns of a domain on the device (CPU builds: OpenMP), the stages of
// rrtmg_sw_stages.hpp run as kernels over (column), (column, g-point) and (column, level), all columns
// in one chunk where the device memory allows (as RrtmgLwBatch). Arrays have the column index fastest: x[k*ncol + col].
#include <cstddef>
#include <memory>

#include "phys/ra_rrtmg_common/batch_memory.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_stages.hpp"

namespace cppwrf::phys {

struct SwBatchInput {
  int ncol;
  int col_begin = 0, col_end = -1;  // the columns computed: [col_begin, col_end) (-1: ncol); a tile's rows
  const rb *coszen, *albedo, *xland, *xice, *snow, *xlat;   // [ncol]
  const rb *dz8w;                                           // [nz*ncol] m
  const rb *p8w, *t8w;                                      // [(nz+1)*ncol] Pa, K
  const rb *p3d, *pi3d, *t3d, *qv, *cldfra, *o3;            // [nz*ncol]
  const rb *qc, *qi, *qs;                                   // nullptr: species absent
  const rb *re_cloud, *re_ice, *re_snow;                    // nullptr: has_req* = 0
  const rb* qr = nullptr;  // split3: rain (WSM3's rain / snow), [nz*ncol]
  bool split3 = false;         // RRTMG's "MP option 3": no F_QI, not warm_rain (LwColumnIn::split3)
  const rb* ecaer = nullptr;   // aer_opt = 1 (a batch made with aer): [(ia*nz + k)*ncol + col] layer AODs
  // aer_opt = 2 / 3 (a batch made with aer): [((q*14 + ib)*nz + k)*ncol + col] tau, ssa, asy (SwColumnIn::aerp)
  const rb* aerp = nullptr;
};

struct SwBatchOutput {
  rb* rthraten;  // [nz*ncol] K/s (0 at night)
  rb* gsw;       // [ncol] W/m2
  // [8*ncol] (may be nullptr): swupt, swuptc, swdnt, swdntc, swupb, swupbc, swdnb, swdnbc (d*ncol + col)
  rb* diag = nullptr;
  rb* rthratenc = nullptr;  // [nz*ncol] clear-sky heating rate (may be nullptr)
  rb* cf = nullptr;         // [ncol] SW cloud forcing (may be nullptr)
  // [7*ncol] (may be nullptr): swvisdir, swvisdif, swnirdir, swnirdif, swddir, swddif, swddirc (d*ncol + col)
  rb* sfc = nullptr;
};

// The g-point / level stages' forms of a batch; -1 (each): the environment's (CPPWRF_SW_SFCDIR / CPPWRF_SW_REUSE,
// CPPWRF_SW_GATHER, CPPWRF_SW_GPOINT_PAD) or the build's default. speed: kSwSfcDir | kSwReuse requested (still
// through rrtmg_sw_speed_flags: none above 48 layers, no kSwReuse with aerosols or without CPPWRF_LOCAL_ROUNDING);
// gather 0 / 1; pad_kb the g-point kernel's launch pad. Set by tests/unit/test_sw_batch_speed.cpp; the model uses the defaults.
struct SwBatchForms {
  int speed = -1, gather = -1, pad_kb = -1;
};

class RrtmgSwBatch {
 public:
  // ncol: the domain's columns (they set the chunk size, rrtmg_chunk_columns)
  // aer: the arrays of the aerosol optical properties (aer_opt = 1: SwBatchInput::ecaer; 2 / 3: aerp)
  RrtmgSwBatch(const RrtmgSwTables& tables, int nlayers, int ncol, bool aer = false, SwBatchForms forms = {});
  int flags() const { return flags_; }  // the optional forms taken (rrtmg_sw_speed_flags)
  int chunk_columns() const { return chunk_; }
  ~RrtmgSwBatch();
  RrtmgSwBatch(const RrtmgSwBatch&) = delete;
  RrtmgSwBatch& operator=(const RrtmgSwBatch&) = delete;
  void run(const RrtmgSwCallConfig& c, const SwBatchInput& in, const SwBatchOutput& out);

 private:
  RrtmgSwTables* d_tables_ = nullptr;  // shared device copies (rrtmg_shared_dev_copy)
  RrtmgLwConsts* d_consts_ = nullptr;
  // the g-point / level stages' optional forms (rrtmg_sw_speed_flags; CPPWRF_SW_SFCDIR, CPPWRF_SW_REUSE)
  int flags_ = 0;
  bool gather_ = false;  // KSwGpointGather (CPPWRF_SW_GATHER)
  int pad_kb_ = 0;       // the g-point kernel's launch pad (CPPWRF_SW_GPOINT_PAD)
  SwLayout lay_;
  int chunk_;
  std::unique_ptr<RrtmgScratch> work_;  // the shared work arrays
};

}  // namespace cppwrf::phys
