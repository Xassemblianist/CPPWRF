// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#include "phys/ra_rrtmg_lw/rrtmg_lw_batch.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <string>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw.hpp"

namespace cppwrf::phys {

namespace {

// Kernel index mapping: chunk column ci and a second index x. GPU: ci on threadIdx.x (coalesced
// column-fastest arrays); OpenMP: ci and x are the two collapsed parallel loops.
#if defined(CPPWRF_USE_GPU)
#define LW_CI(a, b, c) (a)
#define LW_X(a, b, c) (c)
inline Range3D lw_range(int n, int nx) { return Range3D{0, n, 0, 1, 0, nx}; }
// the per-column kernels (one thread per column). CUDA: column_for, blocks of one warp (column_block(), 32 x 1)
// spread the few columns of a chunk over more SMs than parallel_for's 64-thread blocks. HIP keeps parallel_for's 64
// (a 32 x 1 block would leave half of each wave64 idle). Each thread's work is unchanged.
#if defined(CPPWRF_USE_HIP)
template <class K> void lw_per_column(int n, const K& k) { parallel_for(lw_range(n, 1), k); }
#else
template <class K> struct LwPerColumn {
  K k;
  CPPWRF_HD void operator()(int a, int) const { k(a, 0, 0); }
};
template <class K> void lw_per_column(int n, const K& k) { column_for(Range2D{0, n, 0, 1}, LwPerColumn<K>{k}); }
#endif
#else
#define LW_CI(a, b, c) (c)
#define LW_X(a, b, c) (b)
inline Range3D lw_range(int n, int nx) { return Range3D{0, 1, 0, nx, 0, n}; }
template <class K> void lw_per_column(int n, const K& k) { parallel_for(lw_range(n, 1), k); }
#endif

// common part of the kernels: the views of chunk column ci (global column col0 + ci)
struct LwChunk {
  LwLayout lay;
  rb* d;
  int* ip;
  int n;     // columns in this chunk
  int col0;  // first global column
  CPPWRF_FORCEINLINE LwViews views(int ci) const { return lay.views(d, ip, ci, n); }
};

struct KLwPrep {
  LwChunk ch;
  RrtmgLwCallConfig c;
  LwBatchInput in;
  const RrtmgLwTables* t;
  const RrtmgLwConsts* k;
  rb* o3_out;  // LwBatchOutput::o3
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    const int ci = LW_CI(a, b, cc);
    const int col = ch.col0 + ci, nc = in.ncol;
    LwColumnIn x{};
    x.o3_out = o3_out ? SD{o3_out + col, nc} : SD{nullptr, 0};
    x.tsk = in.tsk[col]; x.emiss = in.emiss[col]; x.xland = in.xland[col]; x.xice = in.xice[col];
    x.snow = in.snow[col]; x.xlat = in.xlat[col];
    x.dz8w = col_view(in.dz8w, col, nc);
    x.p8w = col_view(in.p8w, col, nc); x.t8w = col_view(in.t8w, col, nc); x.p3d = col_view(in.p3d, col, nc);
    x.pi3d = col_view(in.pi3d, col, nc); x.t3d = col_view(in.t3d, col, nc); x.qv3d = col_view(in.qv, col, nc);
    x.cldfra3d = col_view(in.cldfra, col, nc); x.o33d = col_view(in.o3, col, nc);
    x.has_qc = in.qc != nullptr; x.has_qi = in.qi != nullptr; x.has_qs = in.qs != nullptr;
    x.qc3d = x.has_qc ? col_view(in.qc, col, nc) : SD{nullptr, 0};
    x.qi3d = x.has_qi ? col_view(in.qi, col, nc) : SD{nullptr, 0};
    x.qs3d = x.has_qs ? col_view(in.qs, col, nc) : SD{nullptr, 0};
    x.split3 = in.split3;
    x.qr3d = in.split3 ? col_view(in.qr, col, nc) : SD{nullptr, 0};
    x.re_cloud = in.re_cloud ? col_view(in.re_cloud, col, nc) : SD{nullptr, 0};
    x.re_ice = in.re_ice ? col_view(in.re_ice, col, nc) : SD{nullptr, 0};
    x.re_snow = in.re_snow ? col_view(in.re_snow, col, nc) : SD{nullptr, 0};
    rrtmg_lw_prep(c, x, ch.views(ci), *t, *k, false);
  }
};

// McICA per (column, subcolumn) from the generator checkpoints (mcica_par)
struct KLwMcica {
  LwChunk ch;
  RrtmgLwCallConfig c;
  McicaJumps jumps;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_mcica_stage(c, LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), jumps);
  }
};

// setcoef per (column, layer): the serial per-column prep is latency-bound, its layer loop runs here in parallel;
// mcica_par: the layer's cloudy-layer flag from KLwMcica's bits first (rrtmg_lw_mcica_layer)
struct KLwSetcoef {
  LwChunk ch;
  const rb* tsk;
  const RrtmgLwTables* t;
  int mcica_par;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    const int ci = LW_CI(a, b, cc);
    const LwViews v = ch.views(ci);
    if (mcica_par) rrtmg_lw_mcica_layer(LW_X(a, b, cc), v);
    rrtmg_lw_setcoef_stage(LW_X(a, b, cc), tsk[ch.col0 + ci], v, *t);
  }
};

// taumol per (column, layer) in band groups [B0, B1), one kernel each (cldprmc with the first): all 16 bands inlined
// in one kernel took ~250 registers per thread; every value is computed by the same band routine from the same
// inputs whatever the grouping (rrtmg_lw_layer)
template <int B0, int B1>
struct KLwLayer {
  LwChunk ch;
  int nlayers;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_layer<B0, B1>(nlayers, LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), *t);
  }
};

// rtrnmc per g-point: the sweeps of 140 g-points run in parallel (the band loop's g-points one after another
// were a chain of 2..16 sweeps per thread); KLwLevel adds them per band in g-point order and forms the level's fluxes
template <int MAX_LAY>
struct KLwGpoint {
  LwChunk ch;
  int nlayers;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_gpointstage<MAX_LAY>(nlayers, LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), *t);
  }
};

// CPPWRF_LW_BANDSWEEP: rtrnmc per (column, band), levels outer (rrtmg_lw_bandsweep), then the level sums of the
// band sums (rrtmg_lw_level, the CPU column driver's stage); in place of KLwGpoint + KLwLevel
struct KLwBandSweep {
  LwChunk ch;
  int nlayers;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_bandsweepstage(nlayers, LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), *t);
  }
};
// CPPWRF_LW_BANDSWEEP=2: the band sweep with the band's g-points in registers (rrtmg_lw_bandsweep2), same launch
struct KLwBandSweep2 {
  LwChunk ch;
  int nlayers;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_bandsweep2stage(nlayers, LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), *t);
  }
};

struct KLwLevelSum {
  LwChunk ch;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_lw_level(LW_X(a, b, cc), ch.views(LW_CI(a, b, cc)), *t);
  }
};

struct KLwLevel {
  LwChunk ch;
  int nlayers;
  const RrtmgLwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    const LwViews v = ch.views(LW_CI(a, b, cc));
    const int lev = LW_X(a, b, cc);
    rrtmg_lw_bandsum_level(nlayers, lev, v, *t);
  }
};

struct KLwFinish {
  LwChunk ch;
  RrtmgLwCallConfig c;
  LwBatchInput in;
  LwBatchOutput out;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    const int ci = LW_CI(a, b, cc);
    const int col = ch.col0 + ci, nc = in.ncol;
    const LwColumnOut o = rrtmg_lw_finish(c, ch.views(ci), col_view(in.pi3d, col, nc),
                                          SD{out.rthraten + col, nc},
                                          out.rthratenc ? SD{out.rthratenc + col, nc} : SD{nullptr, 0});
    out.glw[col] = o.glw;
    if (out.cf) out.cf[col] = o.lwcf;
    if (out.olr) out.olr[col] = o.olr;
    if (out.diag) {
      const rb d[8] = {o.lwupt, o.lwuptc, o.lwdnt, o.lwdntc, o.lwupb, o.lwupbc, o.lwdnb, o.lwdnbc};
      for (int q = 0; q < 8; ++q) out.diag[std::size_t(q) * nc + col] = d[q];
    }
  }
};

}  // namespace

namespace {
// CPPWRF_LW_BANDSWEEP=1: the band sweep form (KLwBandSweep + KLwLevelSum; the layout then holds the band sums);
// 2: the same with the g-points in registers (KLwBandSweep2 + KLwLevelSum); 0: KLwGpoint + KLwLevel. The same bits
// in every form (tests/unit/test_lw_bandsweep.cpp). Default (variable unset or not 0 / 1 / 2): 2 in the CUDA FP32
// identity build (the fastest form there on the Colab G4, CHANGELOG 1.8.0), 0 in every other build
#if defined(CPPWRF_USE_CUDA) && defined(CPPWRF_FP32_IDENTITY)
constexpr int kLwBandsweepDefault = 2;
#else
constexpr int kLwBandsweepDefault = 0;
#endif
int lw_bandsweep_env() {
  static const int mode = [] {
    const char* e = std::getenv("CPPWRF_LW_BANDSWEEP");
    if (e && e[0] >= '0' && e[0] <= '2' && e[1] == '\0') return e[0] - '0';
    return kLwBandsweepDefault;
  }();
  return mode;
}
}  // namespace

RrtmgLwBatch::RrtmgLwBatch(const RrtmgLwTables& tables, int nlayers, int ncol)
    : bandsweep_(lw_bandsweep_env()), lay_(nlayers, bandsweep_ != 0), chunk_(rrtmg_chunk_columns(ncol, lay_.nd * sizeof(rb) + lay_.ni * sizeof(int))) {
  if (nlayers > RRTMG_LW_SWEEP_MAX) throw std::runtime_error("RRTMG LW: too many layers");
  // the band-sweep forms assume RRTMG's g-point layout (rrtmg_lw_standard_bands): other tables stop here instead of
  // taking another path than the g-point form's
  if (bandsweep_ != 0 && !rrtmg_lw_standard_bands(tables))
    throw std::runtime_error("RRTMG LW: the band-sweep form (CPPWRF_LW_BANDSWEEP=" + std::to_string(bandsweep_) +
                             ", the CUDA FP32 identity build's default 2) needs RRTMG's g-point layout (ngs / ngb of "
                             "rrtmg_lw_tables.bin: 16 bands of 10, 12, 16, 14, 16, 8, 12, 8, 12, 6, 8, 8, 4, 2, 2, 2 "
                             "g-points); these tables have another one: run with CPPWRF_LW_BANDSWEEP=0");
  d_tables_ = static_cast<RrtmgLwTables*>(rrtmg_shared_dev_copy(&tables, sizeof(RrtmgLwTables)));
  d_consts_ = static_cast<RrtmgLwConsts*>(rrtmg_shared_dev_copy(&rrtmg_lw_consts(), sizeof(RrtmgLwConsts)));
  work_ = std::make_unique<RrtmgScratch>(lay_.nd * std::size_t(chunk_), lay_.ni * std::size_t(chunk_));
}

RrtmgLwBatch::~RrtmgLwBatch() {
  rrtmg_shared_dev_release(d_tables_);
  rrtmg_shared_dev_release(d_consts_);
}

void RrtmgLwBatch::run(const RrtmgLwCallConfig& c, const LwBatchInput& in, const LwBatchOutput& out) {
  if (c.nlayers != lay_.nl) throw std::runtime_error("RrtmgLwBatch: nlayers differs from the constructor's");
  rb* const d = work_->d();
  int* const ip = work_->i();
  const tile::Whole whole;  // (chunk column, x) index space
  const int col_end = in.col_end < 0 ? in.ncol : in.col_end;
  McicaJumps jumps{};
  if (c.mcica_par) jumps = mcica_jumps(mcica_draws(c.icld, c.nlayers));
  for (int col0 = in.col_begin; col0 < col_end; col0 += chunk_) {
    const int n = CPPWRF_STD_MIN(chunk_, col_end - col0);
    const LwChunk ch{lay_, d, ip, n, col0};
    lw_per_column(n, KLwPrep{ch, c, in, d_tables_, d_consts_, out.o3});
    if (c.mcica_par) parallel_for(lw_range(n, 140), KLwMcica{ch, c, jumps});
    parallel_for(lw_range(n, c.nlayers), KLwSetcoef{ch, in.tsk, d_tables_, c.mcica_par});
#if defined(CPPWRF_USE_GPU)
    parallel_for(lw_range(n, c.nlayers), KLwLayer<0, 3>{ch, c.nlayers, d_tables_});
    parallel_for(lw_range(n, c.nlayers), KLwLayer<3, 6>{ch, c.nlayers, d_tables_});
    parallel_for(lw_range(n, c.nlayers), KLwLayer<6, 10>{ch, c.nlayers, d_tables_});
    parallel_for(lw_range(n, c.nlayers), KLwLayer<10, 13>{ch, c.nlayers, d_tables_});
    parallel_for(lw_range(n, c.nlayers), KLwLayer<13, 16>{ch, c.nlayers, d_tables_});
#else
    parallel_for(lw_range(n, c.nlayers), KLwLayer<0, 16>{ch, c.nlayers, d_tables_});
#endif
    if (bandsweep_) {
      if (bandsweep_ == 2)
        parallel_for(lw_range(n, 16), KLwBandSweep2{ch, c.nlayers, d_tables_});
      else
        parallel_for(lw_range(n, 16), KLwBandSweep{ch, c.nlayers, d_tables_});
      parallel_for(lw_range(n, c.nlayers + 1), KLwLevelSum{ch, d_tables_});
    } else {
      // CPPWRF_LW_GPOINT_PAD: fewer resident blocks per SM (the threads' stack arrays nearer to fitting L2)
      static const int pad_kb = launch_pad_kb("CPPWRF_LW_GPOINT_PAD");
      if (c.nlayers <= 60)
        parallel_for_pad(lw_range(n, 140), KLwGpoint<60>{ch, c.nlayers, d_tables_}, pad_kb);
      else
        parallel_for(lw_range(n, 140), KLwGpoint<RRTMG_LW_SWEEP_MAX>{ch, c.nlayers, d_tables_});
      parallel_for(lw_range(n, c.nlayers + 1), KLwLevel{ch, c.nlayers, d_tables_});
    }
    lw_per_column(n, KLwFinish{ch, c, in, out});
  }
}

}  // namespace cppwrf::phys
