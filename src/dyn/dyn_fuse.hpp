// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Dynamics kernel fusion: producer / consumer kernel pairs of the RK and acoustic steps (and kernels that read the
// same inputs) in one launch, so that fewer bytes cross the device memory. Every value is computed by the same
// operations in the same order as by the separate kernels, from the same inputs; no fusion crosses a halo exchange or
// a boundary update. Only the builds that round every operation on its own (CPPWRF_LOCAL_ROUNDING: CPU, CUDA FP64,
// CUDA FP32 identity, HIP); the fast CUDA FP32 build keeps the separate kernels (ptxas contracts a*b + c there
// depending on the code around it).
//   CPPWRF_DYN_FUSE unset or 1: every fusion; 0: none; another number (decimal or 0x hex): a mask of the bits below.
//   kMuTSum  advance_mu_t: sumflux of ru_m, rv_m in KMuTDiv (it forms the coupled stage velocities anyway), not in
//            KMuTPoint
//   kWwM     advance_mu_t: sumflux of ww_m in KMuTPoint (point-parallel) instead of KMuTCol's serial column loop
//   kTendUV  rk_tendency: the u and v tendencies (KTendUT, KTendVT; 12 inputs in common) in one kernel
//   kWAdv    advance_w: the explicit phi'' (KWRhs) and the explicit w'' (KWExpl) in one column-block launch; t_2ave and
//            the rhs reach KWExpl in shared memory (t_2ave never goes to memory)
//   kPrep    small_step_prep and calc_p_rho (KPrep, KPRho) in one column-block launch; calc_p_rho reads the new
//            phi'', theta'', c2a, alt, mu'' and muts in shared memory
#include <cstdlib>
#include <stdexcept>
#include <string>

#include "core/precision.hpp"

namespace cppwrf::dyn::fuse {

enum : unsigned { kMuTSum = 2u, kWwM = 4u, kTendUV = 8u, kWAdv = 16u, kPrep = 32u, kAll = 62u };

inline unsigned parse_mask(const char* e) {
  if (e == nullptr || *e == '\0') return kAll;
  char* end = nullptr;
  const unsigned long v = std::strtoul(e, &end, 0);
  if (end == e || *end != '\0' || v > 0xffffu) throw std::invalid_argument(std::string("CPPWRF_DYN_FUSE: not a number: ") + e);
  if (v == 1) return kAll;
  return unsigned(v) & kAll;
}

inline unsigned mask() {
#if defined(CPPWRF_LOCAL_ROUNDING)
  static const unsigned m = parse_mask(std::getenv("CPPWRF_DYN_FUSE"));
  return m;
#else
  return 0u;
#endif
}

inline bool on(unsigned bit) { return (mask() & bit) != 0u; }

// CPPWRF_DYN_FUSE_BX: columns per block of the column-block fusions (kWAdv, kPrep): 4, 8 (default) or 16 consecutive
// i (a block holds BX x the levels threads; the values do not depend on it)
inline int block_columns() {
  static const int bx = [] {
    const char* e = std::getenv("CPPWRF_DYN_FUSE_BX");
    if (e == nullptr || *e == '\0') return 8;
    const std::string v(e);
    if (v == "4") return 4;
    if (v == "8") return 8;
    if (v == "16") return 16;
    throw std::invalid_argument("CPPWRF_DYN_FUSE_BX: 4, 8 or 16, not " + v);
  }();
  return bx;
}

}  // namespace cppwrf::dyn::fuse
